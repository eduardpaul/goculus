// Package pipeline runs detection for a set of cameras: one frame source per camera,
// batches of the newest frames to the detector, and a tracker and scene per camera. Each
// processed frame goes to a sink.
//
// The detector is supervised: if it fails (a broken batch, the device gone), it is closed
// and opened again with backoff, while the cameras' ffmpeg sources keep running.
package pipeline

import (
	"cmp"
	"context"
	"errors"
	"fmt"
	"log/slog"
	"sync"
	"time"

	"github.com/eduardpaul/goculus/internal/detect"
	"github.com/eduardpaul/goculus/internal/scene"
	"github.com/eduardpaul/goculus/internal/source"
	"github.com/eduardpaul/goculus/internal/track"
)

// Camera is one camera to run.
type Camera struct {
	Name  string
	URL   string        // RTSP stream (go2rtc) or a video file
	Scene *scene.Config // nil: tracks only, no scene
}

// Config describes a run.
type Config struct {
	Cameras []Camera
	// Open opens the detector. It is called again after the detector fails (with Retry).
	Open      func() (detect.Detector, error)
	Retry     bool // reopen a failed detector (with backoff) instead of returning its error
	FPS       float64
	Keyframes bool
	FFmpeg    string
	Track     track.Config  // Aspect is set per camera from its frames
	Keep      map[int]bool  // classes the detector reports (nil: all)
	MinScore  float32       // detector threshold; the tracker's Low lets ByteTrack see weak detections
	Stall     time.Duration // restart a camera's ffmpeg after this long without a frame (source.Config.Stall)
	// NoFrames: a camera that sent no frame for this long is updated with empty frames
	// (at FPS, until frames come back): its tracks end and its scene empties, with
	// scene.ReasonNoFrames on the events. Without it, a camera that goes blind keeps its
	// last objects, zone occupancy and point levels for as long as it stays blind, and
	// whoever reads them believes someone is still there. 0 = off.
	NoFrames  time.Duration
	OnStatus  func(Status) // detector status changes (optional)
	Logger    *slog.Logger // (slog.Default())
	newSource func(source.Config) frameSource
}

// Status is the detector's condition.
type Status struct {
	Detecting bool
	Detail    string // what is loaded, or what went wrong
}

// Result is one processed frame.
type Result struct {
	Cam        string
	Frame      *source.Frame // nil for an empty update of a camera without frames (Config.NoFrames)
	Letterbox  detect.Letterbox
	Dets       []detect.Det // camera coordinates, those the scene keeps
	Track      track.Result
	Scene      *scene.Output // nil without a scene
	Batch      int           // frames in the detector call this frame was part of
	DetectTime time.Duration // that call's duration
}

type frameSource interface {
	Run(ctx context.Context)
	Latest(seq uint64) *source.Frame
	Name() string
}

type camState struct {
	cam     Camera
	src     frameSource
	tracker *track.Tracker // created on the first frame: they need the camera's aspect
	scene   *scene.Scene
	lastSeq uint64
	seen    time.Time // the last frame's time
	updated time.Time // the last update's (a frame's, or an empty one's)
}

// Run runs until ctx ends (nil) or, without Retry, until the detector fails (its error).
// sink is called from Run's goroutine, once per processed frame, in order per camera.
func Run(ctx context.Context, cfg Config, sink func(Result)) error {
	if len(cfg.Cameras) == 0 || cfg.Open == nil {
		return errors.New("pipeline: no cameras or no detector")
	}
	lg := cmp.Or(cfg.Logger, slog.Default())
	cfg.FPS = cmp.Or(cfg.FPS, 5)
	newSource := cfg.newSource
	if newSource == nil {
		newSource = func(c source.Config) frameSource { return source.New(c) }
	}

	det, err := openDetector(ctx, cfg, lg)
	if err != nil || det == nil {
		return err
	}
	defer func() { det.Close() }()
	in := det.Input()

	ctx, cancel := context.WithCancel(ctx)
	var wg sync.WaitGroup
	defer wg.Wait() // after cancel: every ffmpeg has stopped when Run returns
	defer cancel()
	cams := make([]*camState, 0, len(cfg.Cameras))
	for _, c := range cfg.Cameras {
		src := newSource(source.Config{Name: c.Name, URL: c.URL, FPS: cfg.FPS, Size: in.Size,
			Keyframes: cfg.Keyframes, FFmpeg: cfg.FFmpeg, Stall: cfg.Stall, Logger: lg})
		cams = append(cams, &camState{cam: c, src: src})
		wg.Go(func() { src.Run(ctx) })
	}

	tick := time.NewTicker(time.Duration(float64(time.Second) / cfg.FPS / 2))
	defer tick.Stop()
	for {
		select {
		case <-ctx.Done():
			return nil
		case <-tick.C:
		}
		err := step(ctx, cfg, det, in, cams, sink, lg)
		if err == nil || ctx.Err() != nil {
			continue
		}
		if !cfg.Retry {
			return err
		}
		lg.Error("detector failed, reopening", "err", err)
		status(cfg, Status{Detail: err.Error()})
		det.Close()
		if det, err = openDetector(ctx, cfg, lg); err != nil || det == nil {
			return err
		}
		if det.Input() != in {
			return fmt.Errorf("pipeline: the reopened detector takes %+v, was %+v", det.Input(), in)
		}
	}
}

// openDetector opens the detector; with Retry it keeps trying with backoff (1 s doubling
// to 1 min). It returns nil, nil when ctx ends first.
func openDetector(ctx context.Context, cfg Config, lg *slog.Logger) (detect.Detector, error) {
	backoff := time.Second
	for {
		det, err := cfg.Open()
		if err == nil {
			lg.Info("detector ready", "detector", det.String())
			status(cfg, Status{Detecting: true, Detail: det.String()})
			return det, nil
		}
		if !cfg.Retry {
			return nil, err
		}
		lg.Error("can't open the detector", "err", err, "retry_in", backoff)
		status(cfg, Status{Detail: err.Error()})
		select {
		case <-ctx.Done():
			return nil, nil //nolint:nilnil // stopped while waiting
		case <-time.After(backoff):
		}
		backoff = min(2*backoff, time.Minute)
	}
}

func status(cfg Config, s Status) {
	if cfg.OnStatus != nil {
		cfg.OnStatus(s)
	}
}

// step sends every camera's new frame to the detector, in batches, and handles results.
// Cameras without frames for NoFrames get an empty update instead.
func step(ctx context.Context, cfg Config, det detect.Detector, in detect.InputSpec, cams []*camState,
	sink func(Result), lg *slog.Logger) error {
	now := time.Now() // before Latest: a frame found later is never older than an empty update
	var frames []*source.Frame
	var owners []*camState
	for _, c := range cams {
		if f := c.src.Latest(c.lastSeq); f != nil {
			c.lastSeq = f.Seq
			frames = append(frames, f)
			owners = append(owners, c)
		} else if c.blind(cfg, now) {
			sink(c.empty(now))
		}
	}
	batch := max(in.Batch, 1)
	for start := 0; start < len(frames); start += batch {
		end := min(start+batch, len(frames))
		bufs := make([][]byte, 0, end-start)
		for _, f := range frames[start:end] {
			bufs = append(bufs, f.RGB)
		}
		t := time.Now()
		res, err := det.Detect(ctx, bufs, cfg.MinScore, cfg.Keep)
		if err != nil {
			return err
		}
		took := time.Since(t)
		for i, f := range frames[start:end] {
			r := owners[start+i].process(cfg, in, f, res[i], lg)
			r.Batch, r.DetectTime = end-start, took
			sink(r)
		}
	}
	return nil
}

// process maps one frame's detections to the camera, tracks them and updates the scene.
func (c *camState) process(cfg Config, in detect.InputSpec, f *source.Frame, raw []detect.Det, lg *slog.Logger) Result {
	lb := detect.NewLetterbox(in.Size, f.W, f.H)
	if c.tracker == nil {
		tc := cfg.Track
		tc.Aspect = float64(f.W) / float64(f.H)
		c.tracker = track.New(tc)
		if c.cam.Scene != nil {
			sc := *c.cam.Scene
			sc.Aspect = tc.Aspect
			s, err := scene.New(sc)
			if err != nil {
				lg.Error("scene disabled", "cam", c.cam.Name, "err", err)
			}
			c.scene = s
		}
	}
	dets := make([]detect.Det, 0, len(raw))
	for _, d := range raw {
		if u, ok := lb.Unbox(d); ok && (c.scene == nil || c.scene.Keep(u)) {
			dets = append(dets, u)
		}
	}
	r := Result{Cam: c.cam.Name, Frame: f, Letterbox: lb, Dets: dets}
	r.Track = c.tracker.Update(dets, f.Time)
	if c.scene != nil {
		out := c.scene.Update(f.Time, r.Track)
		r.Scene = &out
	}
	c.seen, c.updated = f.Time, f.Time
	return r
}

// blind tells whether the camera is due an empty update at now: it had frames (a tracker),
// none came for NoFrames, and a frame interval passed since its last update.
func (c *camState) blind(cfg Config, now time.Time) bool {
	return cfg.NoFrames > 0 && c.tracker != nil && now.Sub(c.seen) >= cfg.NoFrames &&
		now.Sub(c.updated) >= time.Duration(float64(time.Second)/cfg.FPS)
}

// empty updates the camera's tracker and scene with a frame without detections at now.
// The tracks it had end at once (they were last seen NoFrames ago, longer than MaxLost
// unless that is set higher), and later empty updates let held levels and guard alerts
// run out as they would for an empty view.
func (c *camState) empty(now time.Time) Result {
	r := Result{Cam: c.cam.Name}
	r.Track = c.tracker.Update(nil, now)
	if c.scene != nil {
		out := c.scene.Update(now, r.Track)
		for i := range out.Events {
			out.Events[i].Reason = scene.ReasonNoFrames
		}
		r.Scene = &out
	}
	c.updated = now
	return r
}
