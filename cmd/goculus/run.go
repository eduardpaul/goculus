package main

// Run runs goculus from its config: detection, tracking and scenes for every camera, with
// events and states published to MQTT (when mqtt.url is set) and logged.
//
//	goculus run -config config.yaml

import (
	"cmp"
	"context"
	"flag"
	"fmt"
	"io"
	"log/slog"
	"maps"
	"slices"
	"strings"
	"sync"
	"time"

	"github.com/eduardpaul/goculus/internal/config"
	"github.com/eduardpaul/goculus/internal/detect"
	"github.com/eduardpaul/goculus/internal/mqtt"
	"github.com/eduardpaul/goculus/internal/pipeline"
	"github.com/eduardpaul/goculus/internal/scene"
)

// staleAfter: a camera without frames this long is reported as not detecting, and its
// tracks end (pipeline.Config.NoFrames), so the two say the same thing at the same time.
const staleAfter = 10 * time.Second

func runCmd(ctx context.Context, args []string, stderr io.Writer) error {
	fs := flag.NewFlagSet("run", flag.ContinueOnError)
	fs.SetOutput(stderr)
	cfgPath := fs.String("config", "config.yaml", "configuration file")
	level := fs.String("log-level", "info", "debug, info, warn or error")
	format := fs.String("log-format", "text", "text or json")
	ffmpeg := fs.String("ffmpeg", "ffmpeg", "ffmpeg binary")
	if err := fs.Parse(args); err != nil {
		return fmt.Errorf("%w: %w", errUsage, err)
	}
	lg, err := newLogger(stderr, *level, *format)
	if err != nil {
		return err
	}
	cfg, err := config.Load(*cfgPath)
	if err != nil {
		return err
	}
	if len(cfg.Cameras) == 0 {
		return fmt.Errorf("%w: %s has no cameras", errUsage, *cfgPath)
	}

	fps := cmp.Or(cfg.Detector.FPS, 5)
	tc := cfg.Tracker(fps)
	keep, err := parseLabels(strings.Join(cfg.Labels(), ","))
	if err != nil {
		return err
	}
	var cams []pipeline.Camera
	for _, name := range cfg.CameraNames() {
		c := cfg.Cameras[name]
		sc := c.Scene(name, 0)
		cams = append(cams, pipeline.Camera{Name: name, URL: cfg.StreamURL(cmp.Or(c.Detect, name)), Scene: &sc})
	}
	dc := detect.Config{Type: cmp.Or(cfg.Detector.Type, "hailo"), Model: cfg.Detector.Model,
		Pose: cfg.Detector.Pose, Batch: cmp.Or(cfg.Detector.Batch, len(cams))}

	var pub *mqtt.Publisher
	if cfg.MQTT.URL != "" {
		password, err := cfg.MQTT.Secret()
		if err != nil {
			return err
		}
		if pub, err = mqtt.Connect(mqtt.Config{URL: cfg.MQTT.URL, User: cfg.MQTT.User, Password: password,
			Prefix: cfg.MQTT.Prefix, Logger: lg}); err != nil {
			return err
		}
		defer pub.Close()
	} else {
		lg.Warn("no mqtt.url: events are only logged")
	}

	st := newStatusBoard(cfg.CameraNames())
	go st.watch(ctx, pub, lg)
	lg.Info("goculus running", "version", buildVersion(), "cameras", len(cams), "fps", fps, "detector", dc.Type)
	return pipeline.Run(ctx, pipeline.Config{
		Cameras:   cams,
		Open:      func() (detect.Detector, error) { return detect.New(dc) },
		Retry:     true,
		FPS:       fps,
		Keyframes: cfg.Detector.Decode == "keyframes",
		FFmpeg:    *ffmpeg,
		Stall:     cfg.Detector.Stall,
		NoFrames:  staleAfter,
		Track:     tc,
		Keep:      keep,
		MinScore:  tc.Low,
		OnStatus:  st.detector,
		Logger:    lg,
	}, func(r pipeline.Result) {
		if r.Frame != nil { // nil: an empty update of a camera without frames
			st.frame(r.Cam, r.Frame.Time)
		}
		if r.Scene == nil {
			return
		}
		logOutput(lg, r.Cam, *r.Scene)
		if pub != nil {
			pub.Frame(r.Cam, *r.Scene)
		}
	})
}

func newLogger(w io.Writer, level, format string) (*slog.Logger, error) {
	var lv slog.Level
	if err := lv.UnmarshalText([]byte(level)); err != nil {
		return nil, fmt.Errorf("%w: -log-level %q", errUsage, level)
	}
	opts := &slog.HandlerOptions{Level: lv}
	switch format {
	case "text":
		return slog.New(slog.NewTextHandler(w, opts)), nil
	case "json":
		return slog.New(slog.NewJSONHandler(w, opts)), nil
	default:
		return nil, fmt.Errorf("%w: -log-format %q", errUsage, format)
	}
}

// logOutput logs events at info, zone, point and guard changes at debug.
func logOutput(lg *slog.Logger, cam string, out scene.Output) {
	for _, e := range out.Events {
		lg.Info(e.String(), "cam", cam)
	}
	for _, z := range out.Zones {
		lg.Debug(z.String(), "cam", cam)
	}
	for _, p := range out.Points {
		lg.Debug(p.String(), "cam", cam)
	}
	for _, g := range out.Guards {
		lg.Debug(g.String(), "cam", cam)
	}
}

// statusBoard keeps each camera's last frame time and the detector's status, and
// publishes a camera's status when it changes.
type statusBoard struct {
	mu        sync.Mutex
	last      map[string]time.Time
	det       pipeline.Status
	published map[string]mqtt.CameraStatus
}

func newStatusBoard(cams []string) *statusBoard {
	b := &statusBoard{last: map[string]time.Time{}, published: map[string]mqtt.CameraStatus{}}
	for _, c := range cams {
		b.last[c] = time.Time{}
	}
	return b
}

func (b *statusBoard) frame(cam string, t time.Time) {
	b.mu.Lock()
	b.last[cam] = t
	b.mu.Unlock()
}

func (b *statusBoard) detector(s pipeline.Status) {
	b.mu.Lock()
	b.det = s
	b.mu.Unlock()
}

// changed returns the cameras whose status differs from the last published one.
func (b *statusBoard) changed(now time.Time) map[string]mqtt.CameraStatus {
	b.mu.Lock()
	defer b.mu.Unlock()
	out := map[string]mqtt.CameraStatus{}
	for _, cam := range slices.Sorted(maps.Keys(b.last)) {
		t := b.last[cam]
		var st mqtt.CameraStatus
		switch {
		case !b.det.Detecting:
			st = mqtt.CameraStatus{Detail: "detector: " + b.det.Detail}
		case t.IsZero():
			st = mqtt.CameraStatus{Detail: "waiting for frames"}
		case now.Sub(t) > staleAfter:
			st = mqtt.CameraStatus{Detail: fmt.Sprintf("no frames for %s", now.Sub(t).Round(time.Second))}
		default:
			st = mqtt.CameraStatus{Detecting: true, Detail: b.det.Detail}
		}
		if prev, ok := b.published[cam]; !ok || prev.Detecting != st.Detecting || (!st.Detecting && prev.Detail != st.Detail) {
			b.published[cam] = st
			out[cam] = st
		}
	}
	return out
}

func (b *statusBoard) watch(ctx context.Context, pub *mqtt.Publisher, lg *slog.Logger) {
	tick := time.NewTicker(2 * time.Second)
	defer tick.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case now := <-tick.C:
			for cam, st := range b.changed(now) {
				lg.Info("camera status", "cam", cam, "detecting", st.Detecting, "detail", st.Detail)
				if pub != nil {
					pub.CameraStatus(cam, st)
				}
			}
		}
	}
}
