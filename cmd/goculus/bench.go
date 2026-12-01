package main

// Bench runs a detector on go2rtc camera streams and prints what it sees.
//
//	goculus bench -model models/yolo26m.hef \
//	    -cam front=rtsp://127.0.0.1:8554/front -cam yard=rtsp://127.0.0.1:8554/yard \
//	    -dur 60s -snap /tmp/snaps -dump /tmp/dets.jsonl
//
// With -track (default) it prints track starts and ends, and the live tracks every 10 s;
// without, every frame's detections. Every 10 s: frames per second, detector time, frame
// age at result, and the CPU and memory of this process and of each ffmpeg. -snap saves
// the letterboxed frame with boxes (red person, green cat, blue dog, yellow other) when a
// track starts. -dump writes every frame's detections for tools/trackreplay.

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"image"
	"image/color"
	"image/jpeg"
	"io"
	"log"
	"log/slog"
	"os"
	"path/filepath"
	"strconv"
	"strings"
	"sync"
	"time"

	"github.com/eduardpaul/goculus/internal/config"
	"github.com/eduardpaul/goculus/internal/detect"
	"github.com/eduardpaul/goculus/internal/dump"
	"github.com/eduardpaul/goculus/internal/scene"
	"github.com/eduardpaul/goculus/internal/source"
	"github.com/eduardpaul/goculus/internal/track"
)

type camFlag []string

func (c *camFlag) String() string     { return strings.Join(*c, ",") }
func (c *camFlag) Set(v string) error { *c = append(*c, v); return nil }

type benchOpts struct {
	cams              camFlag
	config            string
	set               map[string]bool // flags given on the command line
	detType, model    string
	batch             int
	fps, score, gate  float64
	keyframes, track  bool
	maxLost, dur      time.Duration
	labels            string
	snap, dump, ffmpg string
}

func parseBench(args []string, stderr io.Writer) (benchOpts, error) {
	var o benchOpts
	fs := flag.NewFlagSet("bench", flag.ContinueOnError)
	fs.SetOutput(stderr)
	fs.Var(&o.cams, "cam", "name=url, an RTSP stream or a video file (repeatable)")
	fs.StringVar(&o.config, "config", "", "config.yaml: run the cameras' scenes (zones, points) and print their events")
	fs.StringVar(&o.detType, "detector", "hailo", "detector type")
	fs.StringVar(&o.model, "model", "", "model file")
	fs.IntVar(&o.batch, "batch", 0, "frames per detector call (0: one per camera)")
	fs.Float64Var(&o.fps, "fps", 5, "frames per second per camera")
	fs.BoolVar(&o.keyframes, "keyframes", false, "decode only I-frames")
	fs.Float64Var(&o.score, "score", 0.4, "minimum score to report (without -track)")
	fs.BoolVar(&o.track, "track", true, "track objects (the detector threshold drops to the tracker's low threshold)")
	fs.Float64Var(&o.gate, "gate", track.DefaultConfig(5).Gate, "tracker position gate, chi² (0 = off)")
	fs.DurationVar(&o.maxLost, "maxlost", 3*time.Second, "how long a lost track waits")
	fs.StringVar(&o.labels, "labels", "person,cat,dog", "comma-separated labels (empty: all)")
	fs.DurationVar(&o.dur, "dur", 60*time.Second, "how long to run (0: until Ctrl-C)")
	fs.StringVar(&o.snap, "snap", "", "directory for annotated JPEGs")
	fs.StringVar(&o.dump, "dump", "", "write every frame's detections (JSON lines) to this file")
	fs.StringVar(&o.ffmpg, "ffmpeg", "ffmpeg", "ffmpeg binary")
	if err := fs.Parse(args); err != nil {
		return o, fmt.Errorf("%w: %w", errUsage, err)
	}
	o.set = map[string]bool{}
	fs.Visit(func(f *flag.Flag) { o.set[f.Name] = true })
	switch {
	case len(o.cams) == 0:
		return o, fmt.Errorf("%w: at least one -cam name=url", errUsage)
	case o.fps <= 0 || o.fps > 60:
		return o, fmt.Errorf("%w: -fps must be in (0, 60]", errUsage)
	case o.batch < 0:
		return o, fmt.Errorf("%w: -batch must be ≥ 0", errUsage)
	}
	if o.batch == 0 {
		o.batch = len(o.cams)
	}
	return o, nil
}

func parseLabels(s string) (map[int]bool, error) {
	if s == "" {
		return nil, nil //nolint:nilnil // nil keeps every class
	}
	keep := map[int]bool{}
	for l := range strings.SplitSeq(s, ",") {
		c := detect.ClassID(strings.TrimSpace(l))
		if c < 0 {
			return nil, fmt.Errorf("%w: unknown label %q", errUsage, l)
		}
		keep[c] = true
	}
	return keep, nil
}

// benchCam is one camera's state in bench.
type benchCam struct {
	src     *source.Source
	cfg     *config.Camera // its config section, if any
	tracker *track.Tracker // created on the first frame (it needs the aspect)
	scene   *scene.Scene   // likewise
	tracks  []track.Track
	lastSeq uint64
	snap    snapper
}

func bench(ctx context.Context, args []string, stderr io.Writer) error {
	o, err := parseBench(args, stderr)
	if err != nil {
		return err
	}
	var cfg *config.File
	if o.config != "" {
		if cfg, err = config.Load(o.config); err != nil {
			return err
		}
		if !o.set["labels"] {
			o.labels = configLabels(cfg)
		}
	}
	keep, err := parseLabels(o.labels)
	if err != nil {
		return err
	}
	lg := log.New(stderr, "", log.LstdFlags)

	t0 := time.Now()
	det, err := detect.New(detect.Config{Type: o.detType, Model: o.model, Batch: o.batch})
	if err != nil {
		return err
	}
	defer det.Close()
	in := det.Input()
	lg.Printf("detector: %s (loaded in %s)", det, time.Since(t0).Round(time.Millisecond))

	tcfg := track.DefaultConfig(o.fps)
	if cfg != nil {
		tcfg = cfg.Tracker(o.fps)
	}
	if o.set["gate"] || cfg == nil {
		tcfg.Gate = o.gate
	}
	if o.set["maxlost"] || cfg == nil {
		tcfg.MaxLost = o.maxLost
	}
	detScore := float32(o.score)
	if o.track {
		detScore = tcfg.Low
	}

	var enc *dump.Encoder
	if o.dump != "" {
		f, err := os.OpenFile(o.dump, os.O_WRONLY|os.O_CREATE|os.O_TRUNC, 0o640)
		if err != nil {
			return err
		}
		defer f.Close()
		enc = dump.NewEncoder(f)
	}
	if o.snap != "" {
		if err := os.MkdirAll(o.snap, 0o750); err != nil {
			return err
		}
	}

	if o.dur > 0 {
		var cancel context.CancelFunc
		ctx, cancel = context.WithTimeout(ctx, o.dur)
		defer cancel()
	}
	ctx, cancel := context.WithCancel(ctx)
	var wg sync.WaitGroup
	defer wg.Wait() // runs after cancel: every ffmpeg has stopped when bench returns
	defer cancel()

	slogger := slog.New(slog.NewTextHandler(stderr, nil))
	cams := make([]*benchCam, 0, len(o.cams))
	for _, c := range o.cams {
		name, url, ok := strings.Cut(c, "=")
		if !ok || name == "" || strings.ContainsAny(name, `/\`) {
			return fmt.Errorf("%w: bad -cam %q (want name=url; the name can't contain slashes)", errUsage, c)
		}
		src := source.New(source.Config{Name: name, URL: url, FPS: o.fps, Size: in.Size,
			Keyframes: o.keyframes, FFmpeg: o.ffmpg, Logger: slogger})
		bc := &benchCam{src: src, snap: snapper{dir: o.snap, size: in.Size, log: lg}}
		if cfg != nil {
			if c, ok := cfg.Cameras[name]; ok {
				bc.cfg = &c
			} else {
				lg.Printf("%s: not in %s: no scene", name, o.config)
			}
		}
		cams = append(cams, bc)
		wg.Go(func() { src.Run(ctx) })
	}

	b := &benchLoop{lg: lg, det: det, in: in, cams: cams, keep: keep, detScore: detScore,
		minScore: float32(o.score), track: o.track, tcfg: tcfg, enc: enc, cpu: newCPUMeter(), statsT: time.Now()}
	tick := time.NewTicker(time.Duration(float64(time.Second) / o.fps / 2))
	defer tick.Stop()
	for {
		select {
		case <-ctx.Done():
			lg.Print("done")
			return nil
		case <-tick.C:
		}
		if err := b.tick(ctx); err != nil {
			if ctx.Err() != nil {
				return nil
			}
			return err
		}
	}
}

// benchLoop is bench's per-tick work and its running stats.
type benchLoop struct {
	lg       *log.Logger
	det      detect.Detector
	in       detect.InputSpec
	cams     []*benchCam
	keep     map[int]bool
	detScore float32 // threshold given to the detector
	minScore float32 // threshold for printing raw detections (without tracking)
	track    bool
	tcfg     track.Config
	enc      *dump.Encoder
	cpu      *cpuMeter

	nFrames, nCalls               int
	detTime, ageTotal, trackTotal time.Duration
	statsT                        time.Time
}

// tick sends every camera's new frame to the detector (in batches) and handles results.
func (b *benchLoop) tick(ctx context.Context) error {
	var frames []*source.Frame
	var owners []*benchCam
	for _, c := range b.cams {
		if f := c.src.Latest(c.lastSeq); f != nil {
			c.lastSeq = f.Seq
			frames = append(frames, f)
			owners = append(owners, c)
		}
	}
	for start := 0; start < len(frames); start += b.in.Batch {
		end := min(start+b.in.Batch, len(frames))
		bufs := make([][]byte, 0, end-start)
		for _, f := range frames[start:end] {
			bufs = append(bufs, f.RGB)
		}
		t := time.Now()
		res, err := b.det.Detect(ctx, bufs, b.detScore, b.keep)
		if err != nil {
			return err
		}
		b.detTime += time.Since(t)
		b.nCalls++
		for i, f := range frames[start:end] {
			b.frame(owners[start+i], f, res[i])
		}
	}
	if time.Since(b.statsT) >= 10*time.Second {
		b.stats()
	}
	return nil
}

func (b *benchLoop) frame(c *benchCam, f *source.Frame, raw []detect.Det) {
	b.nFrames++
	lb := detect.NewLetterbox(b.in.Size, f.W, f.H)
	if c.cfg != nil && c.scene == nil {
		sc, err := scene.New(c.cfg.Scene(f.Cam, float64(f.W)/float64(f.H)))
		if err != nil {
			b.lg.Printf("%s: %v", f.Cam, err)
			c.cfg = nil
		}
		c.scene = sc
	}
	dets := make([]detect.Det, 0, len(raw))
	for _, d := range raw {
		if u, ok := lb.Unbox(d); ok && (c.scene == nil || c.scene.Keep(u)) {
			dets = append(dets, u)
		}
	}
	b.ageTotal += time.Since(f.Time)
	if b.enc != nil {
		if err := b.enc.Encode(dump.Frame{Cam: f.Cam, T: f.Time.UnixNano(), W: f.W, H: f.H, Dets: dets}); err != nil {
			b.lg.Printf("dump: %v", err)
		}
	}
	if !b.track {
		b.printDets(f, dets)
		c.snap.maybe(f, lb, dets, len(dets) > 0)
		return
	}
	if c.tracker == nil {
		cfg := b.tcfg
		cfg.Aspect = float64(f.W) / float64(f.H)
		c.tracker = track.New(cfg)
	}
	t := time.Now()
	tr := c.tracker.Update(dets, f.Time)
	b.trackTotal += time.Since(t)
	c.tracks = tr.Tracks
	for _, s := range tr.Started {
		fx, fy := s.Box.Foot()
		b.lg.Printf("%s: + #%d %s %.2f foot(%.3f,%.3f)", f.Cam, s.ID, s.Label, s.Box.Score, fx, fy)
	}
	for _, e := range tr.Ended {
		fx, fy := e.Box.Foot()
		b.lg.Printf("%s: - #%d %s after %s, %d hits, last foot(%.3f,%.3f)",
			f.Cam, e.ID, e.Label, e.Last.Sub(e.First).Round(100*time.Millisecond), e.Hits, fx, fy)
	}
	if c.scene != nil {
		out := c.scene.Update(f.Time, tr)
		for _, e := range out.Events {
			b.lg.Printf("%s: %s", f.Cam, e)
		}
		for _, z := range out.Zones {
			b.lg.Printf("%s: %s", f.Cam, z)
		}
		for _, p := range out.Points {
			b.lg.Printf("%s: %s", f.Cam, p)
		}
	}
	var boxes []detect.Det
	for _, tk := range tr.Tracks {
		if tk.State == track.StateTracked {
			boxes = append(boxes, tk.Box)
		}
	}
	c.snap.maybe(f, lb, boxes, len(tr.Started) > 0)
}

func (b *benchLoop) printDets(f *source.Frame, dets []detect.Det) {
	var parts []string
	for _, d := range dets {
		if d.Score < b.minScore {
			continue
		}
		fx, fy := d.Foot()
		parts = append(parts, fmt.Sprintf("%s %.2f foot(%.3f,%.3f) box(%.3f,%.3f,%.3f,%.3f)",
			d.Label, d.Score, fx, fy, d.X1, d.Y1, d.X2, d.Y2))
	}
	if len(parts) > 0 {
		b.lg.Printf("%s #%d: %s", f.Cam, f.Seq, strings.Join(parts, " | "))
	}
}

func (b *benchLoop) stats() {
	el := time.Since(b.statsT)
	var s strings.Builder
	fmt.Fprintf(&s, "stats: %.1f frames/s, detector %.1f ms/call, frame age at result %.0f ms",
		float64(b.nFrames)/el.Seconds(), ms(b.detTime, b.nCalls), ms(b.ageTotal, b.nFrames))
	if b.track {
		fmt.Fprintf(&s, ", track %.3f ms/frame", ms(b.trackTotal, b.nFrames))
	}
	fmt.Fprintf(&s, " | goculus: cpu %.1f%% rss %d MB", b.cpu.pct("self", os.Getpid()), rssMB(os.Getpid()))
	for _, c := range b.cams {
		if pid := c.src.PID(); pid > 0 {
			fmt.Fprintf(&s, " | ffmpeg %s: cpu %.1f%% rss %d MB",
				c.src.Name(), b.cpu.pct(strconv.Itoa(pid), pid), rssMB(pid))
		}
	}
	b.lg.Print(s.String())
	for _, c := range b.cams {
		if len(c.tracks) == 0 {
			continue
		}
		parts := make([]string, 0, len(c.tracks))
		for _, tk := range c.tracks {
			fx, fy := tk.Box.Foot()
			parts = append(parts, fmt.Sprintf("#%d %s %s foot(%.3f,%.3f) v(%+.2f,%+.2f)/s %s",
				tk.ID, tk.Label, tk.State, fx, fy, tk.VX, tk.VY, time.Since(tk.First).Round(time.Second)))
		}
		b.lg.Printf("tracks %s: %s", c.src.Name(), strings.Join(parts, " | "))
	}
	b.nFrames, b.nCalls, b.detTime, b.ageTotal, b.trackTotal, b.statsT = 0, 0, 0, 0, 0, time.Now()
}

func ms(d time.Duration, n int) float64 {
	if n == 0 {
		return 0
	}
	return float64(d.Microseconds()) / 1000 / float64(n)
}

// snapper saves a camera's annotated frames: the first one, then when trigger is set,
// at most every 3 s.
type snapper struct {
	dir  string
	size int
	log  *log.Logger
	done bool
	last time.Time
}

func (s *snapper) maybe(f *source.Frame, lb detect.Letterbox, boxes []detect.Det, trigger bool) {
	if s.dir == "" || (s.done && (!trigger || time.Since(s.last) < 3*time.Second)) {
		return
	}
	s.done, s.last = true, time.Now()
	p := filepath.Join(s.dir, fmt.Sprintf("%s_%s_%d.jpg", f.Cam, f.Time.Format("150405"), f.Seq))
	if err := saveSnap(p, f.RGB, s.size, lb, boxes); err != nil {
		s.log.Printf("snap: %v", err)
		return
	}
	s.log.Printf("%s: saved %s (%d boxes)", f.Cam, p, len(boxes))
}

var palette = map[string]color.RGBA{
	"person": {255, 40, 40, 255},
	"cat":    {40, 255, 40, 255},
	"dog":    {60, 120, 255, 255},
}

// saveSnap writes the letterboxed frame with boxes given in camera coordinates.
func saveSnap(path string, rgb []byte, size int, lb detect.Letterbox, boxes []detect.Det) error {
	img := image.NewRGBA(image.Rect(0, 0, size, size))
	for i, j := 0, 0; i+2 < len(rgb); i, j = i+3, j+4 {
		img.Pix[j], img.Pix[j+1], img.Pix[j+2], img.Pix[j+3] = rgb[i], rgb[i+1], rgb[i+2], 255
	}
	cw := float32(size - 2*lb.PadX)
	ch := float32(size - 2*lb.PadY)
	for _, d := range boxes {
		c, ok := palette[d.Label]
		if !ok {
			c = color.RGBA{255, 220, 0, 255}
		}
		drawBox(img, c,
			lb.PadX+int(d.X1*cw), lb.PadY+int(d.Y1*ch), lb.PadX+int(d.X2*cw), lb.PadY+int(d.Y2*ch))
		fx, fy := d.Foot()
		px, py := lb.PadX+int(fx*cw), lb.PadY+int(fy*ch)
		for dx := -3; dx <= 3; dx++ {
			for dy := -3; dy <= 3; dy++ {
				img.SetRGBA(px+dx, py+dy, c)
			}
		}
	}
	f, err := os.OpenFile(path, os.O_WRONLY|os.O_CREATE|os.O_TRUNC, 0o640)
	if err != nil {
		return err
	}
	return errors.Join(jpeg.Encode(f, img, &jpeg.Options{Quality: 85}), f.Close())
}

// drawBox draws a 2-pixel rectangle.
func drawBox(img *image.RGBA, c color.RGBA, x1, y1, x2, y2 int) {
	for t := range 2 {
		for x := x1; x <= x2; x++ {
			img.SetRGBA(x, y1+t, c)
			img.SetRGBA(x, y2-t, c)
		}
		for y := y1; y <= y2; y++ {
			img.SetRGBA(x1+t, y, c)
			img.SetRGBA(x2-t, y, c)
		}
	}
}

// cpuMeter turns /proc/<pid>/stat CPU ticks into a percentage of one core since the last
// call.
type cpuMeter struct{ last map[string][2]float64 }

func newCPUMeter() *cpuMeter { return &cpuMeter{last: map[string][2]float64{}} }

func (c *cpuMeter) pct(key string, pid int) float64 {
	b, err := os.ReadFile(fmt.Sprintf("/proc/%d/stat", pid))
	if err != nil {
		return 0
	}
	s := string(b)
	f := strings.Fields(s[strings.LastIndexByte(s, ')')+2:]) // after "(comm) "
	if len(f) < 13 {
		return 0
	}
	ut, _ := strconv.ParseFloat(f[11], 64)
	st, _ := strconv.ParseFloat(f[12], 64)
	now := float64(time.Now().UnixNano()) / 1e9
	prev, ok := c.last[key]
	c.last[key] = [2]float64{ut + st, now}
	if !ok || now <= prev[1] {
		return 0
	}
	return (ut + st - prev[0]) / 100 / (now - prev[1]) * 100 // USER_HZ = 100
}

func rssMB(pid int) int {
	b, err := os.ReadFile(fmt.Sprintf("/proc/%d/status", pid))
	if err != nil {
		return 0
	}
	for l := range strings.SplitSeq(string(b), "\n") {
		if f := strings.Fields(l); len(f) >= 2 && f[0] == "VmRSS:" {
			kb, _ := strconv.Atoi(f[1])
			return kb / 1024
		}
	}
	return 0
}

// configLabels is every label the configured cameras follow, comma-separated ("" when a
// camera follows all of them).
func configLabels(cfg *config.File) string {
	seen := map[string]bool{}
	var labels []string
	for _, name := range cfg.CameraNames() {
		c := cfg.Cameras[name]
		if c.Labels == nil {
			return ""
		}
		for _, l := range c.Labels {
			if !seen[l] {
				seen[l] = true
				labels = append(labels, l)
			}
		}
	}
	return strings.Join(labels, ",")
}
