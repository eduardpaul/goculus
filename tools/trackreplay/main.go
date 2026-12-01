// Trackreplay runs the tracker over detections recorded by `goculus bench -dump`, so
// tracker changes can be tried on real sequences without the cameras or the detector.
// With -config, it also runs each camera's scene (zones, points, motion) and prints its
// events.
//
//	go run ./tools/trackreplay -in dets.jsonl [-gate 0 -occlusion=false] [-from 11:38:20 -to 11:38:35 -v]
package main

import (
	"flag"
	"fmt"
	"io"
	"log"
	"os"
	"slices"
	"strings"
	"time"

	"github.com/eduardpaul/goculus/internal/config"
	"github.com/eduardpaul/goculus/internal/detect"
	"github.com/eduardpaul/goculus/internal/dump"
	"github.com/eduardpaul/goculus/internal/scene"
	"github.com/eduardpaul/goculus/internal/track"
)

type opts struct {
	in, from, to string
	config       string
	fps, gate    float64
	verbose      bool
	aspect       bool
	occlusion    bool
	maxLost      time.Duration
	farMatch     float64
	slack        float64
	floor        float64
}

func main() {
	var o opts
	flag.StringVar(&o.in, "in", "", "JSON lines from goculus bench -dump")
	flag.StringVar(&o.config, "config", "", "config.yaml: run the cameras' scenes and print their events")
	flag.Float64Var(&o.fps, "fps", 5, "nominal detection fps")
	flag.StringVar(&o.from, "from", "", "with -v, print frames from this time (15:04:05)")
	flag.StringVar(&o.to, "to", "", "with -v, print frames up to this time")
	flag.BoolVar(&o.verbose, "v", false, "print every frame in [from, to]: detections and tracks")
	flag.Float64Var(&o.gate, "gate", track.DefaultConfig(5).Gate, "Config.Gate (chi² on position; 0 = off)")
	flag.BoolVar(&o.aspect, "aspect", true, "set Config.Aspect from the frame size")
	flag.BoolVar(&o.occlusion, "occlusion", true, "Config.Occlusion (anchor boxes covered from below on their top)")
	flag.Float64Var(&o.farMatch, "farmatch", track.DefaultConfig(5).FarMatch, "Config.FarMatch (foot distance / height; 0 = off)")
	flag.Float64Var(&o.slack, "slack", 0.15, "Config.GateSlack for people and animals (gate position std, × box height)")
	flag.Float64Var(&o.floor, "floor", track.DefaultConfig(5).GateFloor, "Config.GateFloor (absolute gate std, image heights)")
	flag.DurationVar(&o.maxLost, "maxlost", 3*time.Second, "Config.MaxLost")
	flag.Parse()
	if err := run(o, os.Stdout); err != nil {
		log.Fatal(err)
	}
}

func run(o opts, w io.Writer) error {
	f, err := os.Open(o.in)
	if err != nil {
		return err
	}
	defer f.Close()

	var cfg *config.File
	if o.config != "" {
		if cfg, err = config.Load(o.config); err != nil {
			return err
		}
	}
	trackers := map[string]*track.Tracker{}
	scenes := map[string]*scene.Scene{}
	var nFrames, nStarted, nEnded int
	err = dump.Read(f, func(fr dump.Frame) error {
		ts := time.Unix(0, fr.T)
		tr := trackers[fr.Cam]
		if tr == nil {
			tc := track.DefaultConfig(o.fps)
			tc.Gate = o.gate
			tc.FarMatch = o.farMatch
			tc.GateSlack = track.AgileSlack(o.slack)
			tc.GateFloor = o.floor
			tc.MaxLost = o.maxLost
			tc.Occlusion = o.occlusion
			if o.aspect && fr.H > 0 {
				tc.Aspect = float64(fr.W) / float64(fr.H)
			}
			tr = track.New(tc)
			trackers[fr.Cam] = tr
			if cam, ok := cfgCamera(cfg, fr.Cam); ok {
				sc, err := scene.New(cam.Scene(fr.Cam, float64(fr.W)/float64(fr.H)))
				if err != nil {
					return err
				}
				scenes[fr.Cam] = sc
			}
		}
		dets := fr.Dets
		sc := scenes[fr.Cam]
		if sc != nil {
			dets = slices.DeleteFunc(slices.Clone(dets), func(d detect.Det) bool { return !sc.Keep(d) })
		}
		res := tr.Update(dets, ts)
		nFrames++
		nStarted += len(res.Started)
		nEnded += len(res.Ended)
		at := ts.Format("15:04:05.0")
		for _, s := range res.Started {
			fx, fy := s.Box.Foot()
			fmt.Fprintf(w, "%s %s: + #%d %s %.2f foot(%.3f,%.3f)\n", at, fr.Cam, s.ID, s.Label, s.Box.Score, fx, fy)
		}
		for _, e := range res.Ended {
			fx, fy := e.Box.Foot()
			fmt.Fprintf(w, "%s %s: - #%d %s after %s, %d hits, last foot(%.3f,%.3f)\n", at, fr.Cam, e.ID, e.Label,
				e.Last.Sub(e.First).Round(100*time.Millisecond), e.Hits, fx, fy)
		}
		if sc != nil {
			out := sc.Update(ts, res)
			for _, e := range out.Events {
				fmt.Fprintf(w, "%s %s: %s\n", at, fr.Cam, e)
			}
			for _, z := range out.Zones {
				fmt.Fprintf(w, "%s %s: %s\n", at, fr.Cam, z)
			}
			for _, p := range out.Points {
				fmt.Fprintf(w, "%s %s: %s\n", at, fr.Cam, p)
			}
			for _, g := range out.Guards {
				fmt.Fprintf(w, "%s %s: %s\n", at, fr.Cam, g)
			}
		}
		hm := ts.Format("15:04:05")
		inWindow := (o.from == "" || hm >= o.from) && (o.to == "" || hm <= o.to)
		if o.verbose && inWindow {
			printFrame(w, at, fr, res)
		}
		return nil
	})
	if err != nil {
		return err
	}
	fmt.Fprintf(w, "%d frames, %d started, %d ended\n", nFrames, nStarted, nEnded)
	return nil
}

func printFrame(w io.Writer, at string, fr dump.Frame, res track.Result) {
	ds := make([]string, 0, len(fr.Dets))
	for _, d := range fr.Dets {
		fx, fy := d.Foot()
		ds = append(ds, fmt.Sprintf("%s %.2f (%.3f,%.3f) w%.2f h%.2f", d.Label, d.Score, fx, fy, d.X2-d.X1, d.Y2-d.Y1))
	}
	tks := make([]string, 0, len(res.Tracks))
	for _, tk := range res.Tracks {
		fx, fy := tk.Box.Foot()
		tks = append(tks, fmt.Sprintf("#%d %s (%.3f,%.3f) v%+.2f", tk.ID, tk.State, fx, fy, tk.VX))
	}
	fmt.Fprintf(w, "%s   dets: %s\n%s   trks: %s\n", at, strings.Join(ds, " | "), at, strings.Join(tks, " | "))
}

func cfgCamera(cfg *config.File, name string) (config.Camera, bool) {
	if cfg == nil {
		return config.Camera{}, false
	}
	c, ok := cfg.Cameras[name]
	return c, ok
}
