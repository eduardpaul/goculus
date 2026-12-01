package main

// calibrate -serve: a page to click a camera's calibration on its own picture (ground
// marks, things of known height, straight lines for the lens), see it drawn live by the
// same code as calibrate's image, and copy the YAML into the config.

import (
	"bytes"
	"context"
	_ "embed"
	"encoding/base64"
	"encoding/json"
	"errors"
	"fmt"
	"image"
	"image/jpeg"
	"io"
	"math"
	"net"
	"net/http"
	"strconv"
	"strings"
	"sync"
	"time"

	"github.com/eduardpaul/goculus/internal/config"
	"github.com/eduardpaul/goculus/internal/edge"
	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/source"
)

//go:embed calibrate.html
var calibratePage []byte

// calibration is what the page clicks: image points normalized (0–1), ground in metres.
type calibration struct {
	Ground    []groundJSON   `json:"ground"`
	Verticals []verticalJSON `json:"verticals"`
	Lines     [][][2]float64 `json:"lines"`
}

type groundJSON struct {
	Image  [2]float64 `json:"image"`
	Ground [2]float64 `json:"ground"`
}

type verticalJSON struct {
	Bottom [2]float64 `json:"bottom"`
	Top    [2]float64 `json:"top"`
	Height float64    `json:"height"`
}

// calibServer serves the page for one camera.
type calibServer struct {
	name, url, ffmpeg string
	cam               config.Camera
	step              float64

	mu   sync.Mutex
	img  image.Image
	gray *edge.Gray // for snapping lines to edges
	jpeg []byte
}

func serveCalibration(ctx context.Context, addr string, s *calibServer, stdout io.Writer) error {
	if err := s.snapshot(ctx); err != nil {
		return err
	}
	mux := http.NewServeMux()
	mux.HandleFunc("GET /{$}", func(w http.ResponseWriter, _ *http.Request) {
		w.Header().Set("Content-Type", "text/html; charset=utf-8")
		w.Write(calibratePage) //nolint:errcheck // the client went away
	})
	mux.HandleFunc("GET /snapshot.jpg", func(w http.ResponseWriter, _ *http.Request) {
		s.mu.Lock()
		b := s.jpeg
		s.mu.Unlock()
		w.Header().Set("Content-Type", "image/jpeg")
		w.Header().Set("Cache-Control", "no-store")
		w.Write(b) //nolint:errcheck // the client went away
	})
	mux.HandleFunc("POST /snapshot", func(w http.ResponseWriter, r *http.Request) {
		if err := s.snapshot(r.Context()); err != nil {
			http.Error(w, err.Error(), http.StatusBadGateway)
			return
		}
		w.WriteHeader(http.StatusNoContent)
	})
	mux.HandleFunc("GET /api/calibration", func(w http.ResponseWriter, _ *http.Request) {
		writeJSON(w, map[string]any{"camera": s.name, "calibration": fromConfig(s.cam)})
	})
	mux.HandleFunc("POST /api/preview", s.preview)
	mux.HandleFunc("POST /api/snap", s.snap)

	ln, err := net.Listen("tcp", addr)
	if err != nil {
		return err
	}
	srv := &http.Server{Handler: mux, ReadHeaderTimeout: 10 * time.Second}
	fmt.Fprintf(stdout, "calibration page for %s on http://%s/ (Ctrl-C to stop)\n", s.name, displayAddr(ln.Addr()))
	go func() {
		<-ctx.Done()
		sctx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
		defer cancel()
		srv.Shutdown(sctx) //nolint:errcheck // stopping anyway
	}()
	if err := srv.Serve(ln); !errors.Is(err, http.ErrServerClosed) {
		return err
	}
	return nil
}

// displayAddr is the address to type in a browser (the host's name for a wildcard).
func displayAddr(a net.Addr) string {
	host, port, err := net.SplitHostPort(a.String())
	if err != nil || (host != "::" && host != "0.0.0.0" && host != "") {
		return a.String()
	}
	return "<this machine>:" + port
}

func (s *calibServer) snapshot(ctx context.Context) error {
	ctx, cancel := context.WithTimeout(ctx, 30*time.Second)
	defer cancel()
	img, err := source.Snapshot(ctx, s.ffmpeg, s.url)
	if err != nil {
		return err
	}
	var b bytes.Buffer
	if err := jpeg.Encode(&b, img, &jpeg.Options{Quality: 92}); err != nil {
		return err
	}
	g := edge.NewGray(img)
	s.mu.Lock()
	s.img, s.gray, s.jpeg = img, g, b.Bytes()
	s.mu.Unlock()
	return nil
}

// preview draws the posted calibration on the snapshot and returns the image, the report
// and the YAML.
func (s *calibServer) preview(w http.ResponseWriter, r *http.Request) {
	var c calibration
	if err := json.NewDecoder(io.LimitReader(r.Body, 1<<20)).Decode(&c); err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	s.mu.Lock()
	img := s.img
	s.mu.Unlock()
	cam := c.apply(s.cam)
	b := img.Bounds()
	sc := cam.Scene(s.name, float64(b.Dx())/float64(b.Dy()))
	var rep strings.Builder
	out := map[string]any{"yaml": c.yaml()}
	canvas, err := render(img, s.name, sc, s.step, &rep, "the preview")
	if err != nil {
		out["error"] = err.Error()
	} else {
		var buf bytes.Buffer
		if err := jpeg.Encode(&buf, canvas, &jpeg.Options{Quality: 85}); err == nil {
			out["image"] = "data:image/jpeg;base64," + base64.StdEncoding.EncodeToString(buf.Bytes())
		}
	}
	out["report"] = rep.String()
	writeJSON(w, out)
}

// snap finds the edge a few clicks follow (see edge.Snap).
func (s *calibServer) snap(w http.ResponseWriter, r *http.Request) {
	var req struct {
		Clicks [][2]float64 `json:"clicks"`
	}
	if err := json.NewDecoder(io.LimitReader(r.Body, 1<<16)).Decode(&req); err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	clicks := make([]geom.Point, len(req.Clicks))
	for i, c := range req.Clicks {
		clicks[i] = geom.Point{X: c[0], Y: c[1]}
	}
	s.mu.Lock()
	g := s.gray
	s.mu.Unlock()
	pts := [][2]float64{}
	for _, p := range edge.Snap(g, clicks) {
		pts = append(pts, [2]float64{math.Round(p.X*1e5) / 1e5, math.Round(p.Y*1e5) / 1e5})
	}
	writeJSON(w, map[string]any{"points": pts})
}

func writeJSON(w http.ResponseWriter, v any) {
	w.Header().Set("Content-Type", "application/json")
	json.NewEncoder(w).Encode(v) //nolint:errcheck // the client went away
}

func fromConfig(cam config.Camera) calibration {
	c := calibration{Ground: []groundJSON{}, Verticals: []verticalJSON{}, Lines: [][][2]float64{}}
	for _, g := range cam.Ground {
		c.Ground = append(c.Ground, groundJSON{Image: g.Image, Ground: g.Ground})
	}
	for _, v := range cam.Verticals {
		c.Verticals = append(c.Verticals, verticalJSON{Bottom: v.Bottom, Top: v.Top, Height: float64(v.Height)})
	}
	for _, ln := range cam.Lens.Lines {
		pts := make([][2]float64, len(ln))
		for i, p := range ln {
			pts[i] = p
		}
		c.Lines = append(c.Lines, pts)
	}
	return c
}

// apply puts the clicked calibration into a copy of the camera's config.
func (c calibration) apply(cam config.Camera) config.Camera {
	cam.Ground = nil
	for _, g := range c.Ground {
		cam.Ground = append(cam.Ground, config.GroundRef{Image: g.Image, Ground: g.Ground})
	}
	cam.Verticals = nil
	for _, v := range c.Verticals {
		cam.Verticals = append(cam.Verticals, config.VerticalRef{Bottom: v.Bottom, Top: v.Top, Height: config.Metres(v.Height)})
	}
	cam.Lens = config.Lens{}
	for _, ln := range c.Lines {
		if len(ln) == 0 {
			continue
		}
		pg := make(config.Polygon, len(ln))
		for i, p := range ln {
			pg[i] = p
		}
		cam.Lens.Lines = append(cam.Lens.Lines, pg)
	}
	return cam
}

// yaml is the calibration as config lines to paste under cameras.<cam>.
func (c calibration) yaml() string {
	f := func(v float64, digits int) string {
		p := math.Pow(10, float64(digits))
		return strconv.FormatFloat(math.Round(v*p)/p, 'f', -1, 64)
	}
	xy := func(p [2]float64, digits int) string { return "[" + f(p[0], digits) + ", " + f(p[1], digits) + "]" }
	var b strings.Builder
	if len(c.Ground) > 0 {
		b.WriteString("    ground:\n")
		for _, g := range c.Ground {
			fmt.Fprintf(&b, "      - {image: %s, ground: %s}\n", xy(g.Image, 4), xy(g.Ground, 2))
		}
	}
	if len(c.Verticals) > 0 {
		b.WriteString("    verticals:\n")
		for _, v := range c.Verticals {
			fmt.Fprintf(&b, "      - {bottom: %s, top: %s, height: %sm}\n", xy(v.Bottom, 4), xy(v.Top, 4), f(v.Height, 2))
		}
	}
	var lines []string
	for _, ln := range c.Lines {
		if len(ln) == 0 {
			continue
		}
		pts := make([]string, len(ln))
		for i, p := range ln {
			pts[i] = xy(p, 4)
		}
		lines = append(lines, "        - ["+strings.Join(pts, ", ")+"]\n")
	}
	if len(lines) > 0 {
		b.WriteString("    lens:\n      lines:\n")
		for _, l := range lines {
			b.WriteString(l)
		}
	}
	return b.String()
}
