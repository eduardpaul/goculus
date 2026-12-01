// Trackreplay runs the tracker over detections recorded by `goculus bench -dump`, so
// tracker changes can be tried on real sequences without the cameras or the detector.
//
//	go run ./tools/trackreplay -in dets.jsonl [-gate 0 -occlusion=false] [-from 11:38:20 -to 11:38:35 -v]
package main

import (
	"flag"
	"fmt"
	"io"
	"log"
	"os"
	"strings"
	"time"

	"github.com/eduardpaul/goculus/internal/dump"
	"github.com/eduardpaul/goculus/internal/track"
)

type opts struct {
	in, from, to string
	fps, gate    float64
	verbose      bool
	aspect       bool
	occlusion    bool
	maxLost      time.Duration
}

func main() {
	var o opts
	flag.StringVar(&o.in, "in", "", "JSON lines from goculus bench -dump")
	flag.Float64Var(&o.fps, "fps", 5, "nominal detection fps")
	flag.StringVar(&o.from, "from", "", "with -v, print frames from this time (15:04:05)")
	flag.StringVar(&o.to, "to", "", "with -v, print frames up to this time")
	flag.BoolVar(&o.verbose, "v", false, "print every frame in [from, to]: detections and tracks")
	flag.Float64Var(&o.gate, "gate", track.DefaultConfig(5).Gate, "Config.Gate (chi² on position; 0 = off)")
	flag.BoolVar(&o.aspect, "aspect", true, "set Config.Aspect from the frame size")
	flag.BoolVar(&o.occlusion, "occlusion", true, "Config.Occlusion (anchor boxes covered from below on their top)")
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

	trackers := map[string]*track.Tracker{}
	var nFrames, nStarted, nEnded int
	err = dump.Read(f, func(fr dump.Frame) error {
		ts := time.Unix(0, fr.T)
		tr := trackers[fr.Cam]
		if tr == nil {
			cfg := track.DefaultConfig(o.fps)
			cfg.Gate = o.gate
			cfg.MaxLost = o.maxLost
			cfg.Occlusion = o.occlusion
			if o.aspect && fr.H > 0 {
				cfg.Aspect = float64(fr.W) / float64(fr.H)
			}
			tr = track.New(cfg)
			trackers[fr.Cam] = tr
		}
		res := tr.Update(fr.Dets, ts)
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
