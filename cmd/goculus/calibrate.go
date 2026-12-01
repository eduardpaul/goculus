package main

// Calibrate grabs a frame from a camera and draws its calibration on it, so it can be
// checked by eye:
//
//   - always: an image-coordinate grid (0.1 steps), to read off where marks are;
//   - with ground marks (cameras.<cam>.ground): the projected ground grid (1 m), which
//     must lie on the ground's own lines (tile joints, kerbs), each mark with how far off
//     it is, and the fit error;
//   - the lens's straight lines, as clicked and as fitted (cyan), the grid bent like the
//     camera sees it;
//   - things of known height, with what they measure back, and 1.7 m poles on the marks;
//   - the zones and points.
//
//	goculus calibrate -config config.yaml -cam backyard=rtsp://127.0.0.1:8554/backyard
//
// With -serve :8099 it serves a page instead (calibrate_serve.go): click the marks,
// heights and lines on the picture, see this same drawing live, copy the YAML.

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"image"
	"image/jpeg"
	"io"
	"math"
	"os"
	"strings"
	"time"

	"github.com/eduardpaul/goculus/internal/config"
	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/overlay"
	"github.com/eduardpaul/goculus/internal/scene"
	"github.com/eduardpaul/goculus/internal/source"
)

func calibrate(ctx context.Context, args []string, stdout, stderr io.Writer) error {
	fs := flag.NewFlagSet("calibrate", flag.ContinueOnError)
	fs.SetOutput(stderr)
	cfgPath := fs.String("config", "", "config.yaml (required)")
	camArg := fs.String("cam", "", "name=url of the camera: name as in the config, url its stream (or an image/video file)")
	out := fs.String("out", "", "image to write (default <name>-calibration.jpg)")
	step := fs.Float64("grid", 1, "metres between ground grid lines")
	ffmpeg := fs.String("ffmpeg", "ffmpeg", "ffmpeg binary")
	serve := fs.String("serve", "", "serve a page to click the calibration on the camera's picture at this address (e.g. :8099)")
	if err := fs.Parse(args); err != nil {
		return fmt.Errorf("%w: %w", errUsage, err)
	}
	name, url, ok := strings.Cut(*camArg, "=")
	if *cfgPath == "" || !ok || name == "" || *step <= 0 {
		return fmt.Errorf("%w: -config and -cam name=url are required; -grid must be positive", errUsage)
	}
	cfg, err := config.Load(*cfgPath)
	if err != nil {
		return err
	}
	cam, ok := cfg.Cameras[name]
	if !ok {
		return fmt.Errorf("%w: camera %q is not in %s", errUsage, name, *cfgPath)
	}
	if *out == "" {
		*out = name + "-calibration.jpg"
	}
	if *serve != "" {
		return serveCalibration(ctx, *serve, &calibServer{name: name, url: url, ffmpeg: *ffmpeg, cam: cam, step: *step}, stdout)
	}

	ctx, cancel := context.WithTimeout(ctx, 30*time.Second)
	defer cancel()
	img, err := source.Snapshot(ctx, *ffmpeg, url)
	if err != nil {
		return err
	}
	b := img.Bounds()
	sc := cam.Scene(name, float64(b.Dx())/float64(b.Dy()))
	var rep strings.Builder
	c, err := render(img, name, sc, *step, &rep, *out)
	if err != nil {
		return err
	}

	f, err := os.OpenFile(*out, os.O_WRONLY|os.O_CREATE|os.O_TRUNC, 0o640)
	if err != nil {
		return err
	}
	if err := errors.Join(jpeg.Encode(f, c, &jpeg.Options{Quality: 90}), f.Close()); err != nil {
		return err
	}
	fmt.Fprint(stdout, rep.String())
	return nil
}

// render draws the camera's calibration on img and writes what it found to w (out names
// where the image goes, for the report).
func render(img image.Image, name string, sc scene.Config, step float64, w io.Writer, out string) (*overlay.Canvas, error) {
	b := img.Bounds()
	c := overlay.New(img)
	imageGrid(c, len(sc.Ground) == 0)

	lens, lensFit, err := sc.Lens.Build(sc.Aspect)
	if err != nil {
		return nil, fmt.Errorf("lens: %w", err)
	}
	drawLines(c, sc.Lens.Lines, lens)
	var g *ground
	if len(sc.Ground) > 0 {
		if g, err = fitGround(sc.Ground, lens); err != nil {
			return nil, err
		}
		g.draw(c, step)
	}
	drawZones(c, sc, g)
	if err := drawPoints(c, sc, g); err != nil {
		return nil, err
	}
	var v *verticals
	if g != nil && len(sc.Verticals) > 0 {
		if v, err = checkVerticals(g, sc); err != nil {
			return nil, err
		}
		v.draw(c, g)
	}
	report(w, name, out, b.Dx(), b.Dy(), g)
	reportLens(w, lens, lensFit, b.Dy())
	v.report(w, g)
	return c, nil
}

// imageGrid draws lines every 0.1 of the image, to read mark positions. Without ground
// calibration it is the main grid, labelled; with it, faint, labelled only along the top
// (the ground grid's labels use the left edge).
func imageGrid(c *overlay.Canvas, main bool) {
	alpha := 0.18
	if main {
		alpha = 0.4
	}
	for i := 1; i < 10; i++ {
		v := float64(i) / 10
		c.Line(geom.Point{X: v, Y: 0}, geom.Point{X: v, Y: 1}, overlay.White, 1, alpha)
		c.Line(geom.Point{X: 0, Y: v}, geom.Point{X: 1, Y: v}, overlay.White, 1, alpha)
		c.Text(geom.Point{X: v + 0.003, Y: 0.005}, fmt.Sprintf("x %.1f", v), overlay.White)
		if main {
			c.Text(geom.Point{X: 0.003, Y: v + 0.005}, fmt.Sprintf("y %.1f", v), overlay.White)
		}
	}
}

// ground is a fitted calibration: image → ground and back.
type ground struct {
	lens      *geom.Lens // nil: none; the homographies work on undistorted points
	refs      []scene.GroundRef
	toGround  geom.Homography
	toImage   geom.Homography
	rms       float64
	frontSign float64 // sign of toImage's denominator on the camera's side
}

func fitGround(refs []scene.GroundRef, lens *geom.Lens) (*ground, error) {
	img, gnd := make([]geom.Point, len(refs)), make([]geom.Point, len(refs))
	for i, r := range refs {
		img[i], gnd[i] = lens.Undistort(r.Image), r.Ground
	}
	toGround, rms, err := geom.FitHomography(img, gnd)
	if err != nil {
		return nil, fmt.Errorf("ground: %w", err)
	}
	toImage, _, err := geom.FitHomography(gnd, img)
	if err != nil {
		return nil, fmt.Errorf("ground: %w", err)
	}
	return &ground{lens: lens, refs: refs, toGround: toGround, toImage: toImage, rms: rms,
		frontSign: math.Copysign(1, toImage.Side(gnd[0]))}, nil
}

// image maps a ground point to the image, if it is on the camera's side of the horizon.
func (g *ground) image(p geom.Point) (geom.Point, bool) {
	if g.toImage.Side(p)*g.frontSign <= 0 {
		return geom.Point{}, false
	}
	u, ok := g.toImage.Apply(p)
	if !ok || !g.lens.Covers(g.lens.Distort(u)) {
		return geom.Point{}, false
	}
	return g.lens.Distort(u), true
}

// draw draws the ground grid around the marks, and the marks.
func (g *ground) draw(c *overlay.Canvas, step float64) {
	minX, minY, maxX, maxY := math.Inf(1), math.Inf(1), math.Inf(-1), math.Inf(-1)
	for _, r := range g.refs {
		minX, maxX = min(minX, r.Ground.X), max(maxX, r.Ground.X)
		minY, maxY = min(minY, r.Ground.Y), max(maxY, r.Ground.Y)
	}
	const margin = 2 // metres of grid beyond the marks
	minX, minY = math.Floor((minX-margin)/step)*step, math.Floor((minY-margin)/step)*step
	maxX, maxY = math.Ceil((maxX+margin)/step)*step, math.Ceil((maxY+margin)/step)*step
	for x := minX; x <= maxX+1e-9; x += step {
		g.line(c, geom.Point{X: x, Y: minY}, geom.Point{X: x, Y: maxY}, fmt.Sprintf("x %gm", x))
	}
	for y := minY; y <= maxY+1e-9; y += step {
		g.line(c, geom.Point{X: minX, Y: y}, geom.Point{X: maxX, Y: y}, fmt.Sprintf("y %gm", y))
	}
	for i, r := range g.refs {
		c.Dot(r.Image, overlay.Yellow, 5)
		if p, ok := g.image(r.Ground); ok {
			c.Cross(p, overlay.Red, 7)
		}
		c.Text(geom.Point{X: r.Image.X + 0.01, Y: r.Image.Y + 0.01},
			fmt.Sprintf("%s (%g,%g) %.0fcm", mark(i), r.Ground.X, r.Ground.Y, 100*g.residual(r)), overlay.Yellow)
	}
}

// line draws a ground segment in short pieces (straight on the ground, straight on the
// image too, but it may cross the horizon), labelled where it first enters the image.
func (g *ground) line(c *overlay.Canvas, a, b geom.Point, label string) {
	const pieces = 200
	var prev geom.Point
	prevOK, labelled := false, false
	for i := 0; i <= pieces; i++ {
		t := float64(i) / pieces
		p, ok := g.image(geom.Point{X: a.X + (b.X-a.X)*t, Y: a.Y + (b.Y-a.Y)*t})
		ok = ok && p.X > -1 && p.X < 2 && p.Y > -1 && p.Y < 2
		if ok && prevOK {
			c.Line(prev, p, overlay.Green, 1, 0.8)
		}
		if ok && !labelled && p.X >= 0 && p.X <= 0.95 && p.Y >= 0.05 && p.Y <= 0.97 {
			c.Text(p, label, overlay.Green)
			labelled = true
		}
		prev, prevOK = p, ok
	}
}

// residual is how far (metres) a mark's image position lands from its measured ground
// position.
func (g *ground) residual(r scene.GroundRef) float64 {
	p, ok := g.toGround.Apply(g.lens.Undistort(r.Image))
	if !ok {
		return math.Inf(1)
	}
	return geom.Dist(p, r.Ground)
}

func mark(i int) string { return string(rune('A' + i%26)) }

// drawZones draws image zones as they are and ground zones through the calibration
// (their edges sampled, so they bend with the view).
func drawZones(c *overlay.Canvas, sc scene.Config, g *ground) {
	for _, z := range sc.Zones {
		pg := z.Polygon
		if z.Ground != nil && g != nil {
			pg = groundOutline(g, z.Ground)
		}
		if len(pg) == 0 {
			continue
		}
		col := overlay.Cyan
		label := "zone " + z.Name
		if z.Guard != nil {
			col, label = overlay.Red, label+" (guarded)"
		}
		c.Polyline(pg, col, 2, true)
		c.Text(pg[0], label, col)
	}
}

// groundOutline is a ground polygon as the camera sees it: its edges sampled, so they bend
// with the view (and the lens).
func groundOutline(g *ground, pg geom.Polygon) []geom.Point {
	var out []geom.Point
	for i, a := range pg {
		b := pg[(i+1)%len(pg)]
		for k := range 20 {
			t := float64(k) / 20
			if p, ok := g.image(geom.Point{X: a.X + t*(b.X-a.X), Y: a.Y + t*(b.Y-a.Y)}); ok {
				out = append(out, p)
			}
		}
	}
	return out
}

// verticals is the height calibration: the vertical references and how each measures back.
type verticals struct {
	refs []geom.VerticalRef
	back []float64
	m    *geom.Metrology
}

func checkVerticals(g *ground, sc scene.Config) (*verticals, error) {
	refs := make([]geom.VerticalRef, len(sc.Verticals))
	for i, v := range sc.Verticals {
		refs[i] = geom.VerticalRef{Bottom: g.lens.Undistort(v.Bottom), Top: g.lens.Undistort(v.Top), Height: v.Height}
	}
	m, back, err := geom.NewMetrology(g.toGround, sc.Aspect, refs)
	if err != nil {
		return nil, err
	}
	return &verticals{refs: sc.Verticals, back: back, m: m}, nil
}

// draw shows each reference (orange, its height and what it measures back) and a 1.7 m
// pole on every ground mark: a person standing there should reach its top.
func (v *verticals) draw(c *overlay.Canvas, g *ground) {
	for i, r := range v.refs {
		c.Line(r.Bottom, r.Top, overlay.Orange, 3, 1)
		c.Dot(r.Bottom, overlay.Orange, 4)
		c.Text(geom.Point{X: r.Top.X + 0.008, Y: r.Top.Y}, fmt.Sprintf("V%d %.2fm, measures %.2fm", i+1, r.Height, v.back[i]), overlay.Orange)
	}
	for _, r := range g.refs {
		foot := g.lens.Undistort(r.Image)
		top, ok := v.m.Top(foot, 1.7)
		if !ok {
			continue
		}
		var pole []geom.Point // straight without the lens: bent like the camera sees it
		for i := range 11 {
			f := float64(i) / 10
			pole = append(pole, g.lens.Distort(geom.Point{X: foot.X + f*(top.X-foot.X), Y: foot.Y + f*(top.Y-foot.Y)}))
		}
		c.Polyline(pole, overlay.White, 2, false)
		c.Cross(pole[len(pole)-1], overlay.White, 4)
	}
}

// drawLines shows the lens's straight lines as clicked (cyan dots) and, when there is a
// lens, the straight line each was fitted to, bent back into the camera's view.
func drawLines(c *overlay.Canvas, lines [][]geom.Point, lens *geom.Lens) {
	for i, ln := range lines {
		for _, p := range ln {
			c.Dot(p, overlay.Cyan, 3)
		}
		if len(ln) < 2 {
			continue
		}
		a, b := lens.Undistort(ln[0]), lens.Undistort(ln[len(ln)-1])
		var bent []geom.Point
		for k := range 41 {
			f := float64(k) / 40
			bent = append(bent, lens.Distort(geom.Point{X: a.X + f*(b.X-a.X), Y: a.Y + f*(b.Y-a.Y)}))
		}
		c.Polyline(bent, overlay.Cyan, 1, false)
		c.Text(geom.Point{X: ln[0].X + 0.005, Y: ln[0].Y + 0.005}, fmt.Sprintf("L%d", i+1), overlay.Cyan)
	}
}

// reportLens says what the lens is, how straight its lines came out, and whether the
// image's corners are beyond what the model covers.
func reportLens(w io.Writer, lens *geom.Lens, fit geom.LensFit, height int) {
	switch {
	case lens == nil:
		fmt.Fprintln(w, `  no lens: a wide lens bends straight lines, and positions near the edges come out
  off (tens of centimetres). Click 4 or more lines that are straight in the world (fence
  tops, pool edges, tile joints), ~15 points each, spread over the image:
  lens: {lines: [[[x, y], [x, y], …], …]}`)
		return
	case fit.Lines > 0:
		fmt.Fprintf(w, "  lens: k1 %.3f k2 %.3f from %d lines: %.1f px off straight → %.1f px\n",
			lens.K1, lens.K2, fit.Lines, float64(height)*fit.Before, float64(height)*fit.After)
		if fit.Dropped > 0 {
			fmt.Fprintf(w, "  %d points were off their line's edge and left out (a click or a snap on another edge?)\n", fit.Dropped)
		}
		if float64(height)*fit.After > 2 {
			fmt.Fprintln(w, "  the lines are still more than 2 px off: check the clicks (all points on the same straight edge?)")
		}
	default:
		fmt.Fprintf(w, "  lens: k1 %.3f k2 %.3f (given)\n", lens.K1, lens.K2)
	}
	if !lens.Covers(geom.Point{X: 0, Y: 0}) {
		fmt.Fprintln(w, "  the image's corners are beyond what the lens model covers: positions there are guesses")
	}
}

func (v *verticals) report(w io.Writer, g *ground) {
	if g == nil {
		return
	}
	if v == nil {
		fmt.Fprintln(w, `  no verticals: add 2 or more (wall corners, posts, door frames with a known height)
  to measure people's heights: verticals: [{bottom: [x, y], top: [x, y], height: 2.4}]`)
		return
	}
	fmt.Fprintf(w, "  %d vertical references:\n", len(v.refs))
	for i, r := range v.refs {
		fmt.Fprintf(w, "  V%d %.2f m measures %.2f m (%+.0f cm)\n", i+1, r.Height, v.back[i], 100*(v.back[i]-r.Height))
	}
	if len(v.refs) == 1 {
		fmt.Fprintln(w, "  1 vertical: verticals are taken as straight up the image; add a second, far from it.")
	}
	fmt.Fprintln(w, "  White poles are 1.7 m tall on each ground mark: someone that tall standing there reaches the cross.")
}

func drawPoints(c *overlay.Canvas, sc scene.Config, g *ground) error {
	for _, p := range sc.Points {
		var center geom.Point
		var ring []geom.Point
		switch {
		case p.Area != nil && g != nil:
			outline := groundOutline(g, p.Area)
			if len(outline) == 0 {
				continue
			}
			c.Polyline(outline, overlay.Magenta, 2, true)
			c.Text(outline[0], fmt.Sprintf("light %s (fade %gm)", p.Name, p.Fade), overlay.Magenta)
			continue
		case p.Ground != nil && g != nil:
			ok := false
			if center, ok = g.image(*p.Ground); !ok {
				return fmt.Errorf("point %s is behind the camera", p.Name)
			}
			for k := range 49 {
				a := 2 * math.Pi * float64(k) / 48
				if q, ok := g.image(geom.Point{X: p.Ground.X + p.Radius*math.Cos(a), Y: p.Ground.Y + p.Radius*math.Sin(a)}); ok {
					ring = append(ring, q)
				}
			}
		case p.At != nil:
			center = *p.At
			for k := range 49 {
				a := 2 * math.Pi * float64(k) / 48
				ring = append(ring, geom.Point{X: center.X + p.Radius*math.Cos(a)/sc.Aspect, Y: center.Y + p.Radius*math.Sin(a)})
			}
		default:
			continue
		}
		c.Polyline(ring, overlay.Magenta, 2, false)
		c.Dot(center, overlay.Magenta, 5)
		c.Text(geom.Point{X: center.X + 0.01, Y: center.Y - 0.03}, "point "+p.Name, overlay.Magenta)
	}
	return nil
}

func report(w io.Writer, name, out string, width, height int, g *ground) {
	if g == nil {
		fmt.Fprintf(w, `%s: no ground calibration yet. Wrote %s (%d×%d) with an image grid.

To calibrate: pick 5 or more marks on the ground you can see (tile corners, the corners
of a lawn, posts; spread over the area, not in a line), measure where each is in metres
from one origin shared by every camera (say the corner by the back door: x along the
house, y into the garden), read their image positions on the grid, and add them:

  cameras:
    %s:
      ground:
        - {image: [0.08, 0.95], ground: [0, 0]}
        - ...

then run calibrate again: the green 1 m grid must lie on the ground's own lines.
`, name, out, width, height, name)
		return
	}
	fmt.Fprintf(w, "%s: %d ground marks, fit error %.1f cm rms\n", name, len(g.refs), 100*g.rms)
	worst, wi := 0.0, 0
	for i, r := range g.refs {
		res := g.residual(r)
		fmt.Fprintf(w, "  %s image (%.3f, %.3f) → ground (%g, %g) m: off by %.1f cm\n",
			mark(i), r.Image.X, r.Image.Y, r.Ground.X, r.Ground.Y, 100*res)
		if res > worst {
			worst, wi = res, i
		}
	}
	switch {
	case len(g.refs) == 4:
		fmt.Fprintln(w, "  4 marks always fit exactly, so a mismeasured one can't show: add a fifth.")
	case worst > 0.05 && worst > 2*g.rms:
		fmt.Fprintf(w, "  mark %s is off by much more than the others (%.0f cm): re-measure it, "+
			"or check its image position.\n", mark(wi), 100*worst)
	}
	fmt.Fprintf(w, "Wrote %s (%d×%d): the green %s grid must lie on the ground's own lines (tile joints, edges).\n",
		out, width, height, "1 m")
}
