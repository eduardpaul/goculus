package sim_test

import (
	"fmt"
	"math/rand/v2"
	"slices"
	"testing"
	"time"

	"gopkg.in/yaml.v3"

	"github.com/eduardpaul/goculus/internal/config"
	"github.com/eduardpaul/goculus/internal/detect"
	"github.com/eduardpaul/goculus/internal/scene"
	"github.com/eduardpaul/goculus/internal/sim"
	"github.com/eduardpaul/goculus/internal/track"
)

// run plays the synthetic backyard through what goculus runs on a camera: the simulated
// detector (YOLO-like noise and misses), the tracker and the scene, configured from the
// installer's config (calibration marks with tape and reading errors), with or without a
// pose model. It returns every event and every guard state, with their time in seconds
// from the start.
func run(t *testing.T, seed uint64, pose bool) ([]scene.Event, []guardAt, int) {
	t.Helper()
	sc, err := sim.Load("../../examples/synth/backyard.yaml")
	if err != nil {
		t.Fatal(err)
	}
	rng := rand.New(rand.NewPCG(seed, 2))
	b, err := yaml.Marshal(sc.Config(rng, "backyard"))
	if err != nil {
		t.Fatal(err)
	}
	f, err := config.Parse(b)
	if err != nil {
		t.Fatalf("%v\n%s", err, b)
	}
	aspect := float64(sc.Camera.Width) / float64(sc.Camera.Height)
	scn, err := scene.New(f.Cameras["backyard"].Scene("backyard", aspect))
	if err != nil {
		t.Fatal(err)
	}
	tc := f.Tracker(sc.FPS)
	tc.Aspect = aspect
	tr := track.New(tc)

	base := time.Date(2026, 6, 1, 12, 0, 0, 0, time.UTC)
	var events []scene.Event
	var guards []guardAt
	people := 0
	for i := range sc.Frames() {
		ts := base.Add(time.Duration(sc.Time(i) * float64(time.Second)))
		dets := sc.Truth(i).Detections(rng, sim.DefaultNoise)
		if !pose {
			for j := range dets {
				dets[j].Keypoints = nil
			}
		}
		dets = slices.DeleteFunc(dets, func(d detect.Det) bool { return !scn.Keep(d) })
		out := scn.Update(ts, tr.Update(dets, ts))
		for _, e := range out.Events {
			if e.Type == scene.EventObjectStart && e.Label == "person" {
				people++
			}
		}
		events = append(events, out.Events...)
		for _, g := range out.Guards {
			guards = append(guards, guardAt{sc.Time(i), g})
		}
	}
	return events, guards, people
}

type guardAt struct {
	t float64
	scene.GuardState
}

var levels = map[string]int{"none": 0, "notice": 1, "warning": 2, "critical": 3}

// level is the zone's guard level at t (the last state published at or before t).
func level(guards []guardAt, zone string, t float64) string {
	l := "none"
	for _, g := range guards {
		if g.t > t {
			break
		}
		if g.Zone == zone {
			l = g.Level
		}
	}
	return l
}

// first is the first approach event for zone at level ≥ min within [from, to] seconds.
func first(events []scene.Event, zone, min string, from, to float64) (scene.Event, bool) {
	for _, e := range events {
		at := sec(e.TS)
		if e.Type == scene.EventZoneApproach && e.Zone == zone && levels[e.Level] >= levels[min] && at >= from && at <= to {
			return e, true
		}
	}
	return scene.Event{}, false
}

func sec(ts time.Time) float64 {
	return ts.Sub(time.Date(2026, 6, 1, 12, 0, 0, 0, time.UTC)).Seconds()
}

// TestBackyard checks the stories of examples/synth/backyard.yaml, with three seeds of
// detector noise and calibration error, with a pose model and without (heights only).
func TestBackyard(t *testing.T) {
	t.Parallel()
	for _, pose := range []bool{true, false} {
		t.Run(fmt.Sprintf("pose %v", pose), func(t *testing.T) {
			t.Parallel()
			backyard(t, pose)
		})
	}
}

func backyard(t *testing.T, pose bool) {
	for _, seed := range []uint64{1, 2, 3} {
		events, guards, people := run(t, seed, pose)

		// The toddler walks to the pool alone: critical before reaching the edge (at
		// 41 s), as a child.
		if e, ok := first(events, "pool", "critical", 34, 41); !ok {
			t.Errorf("seed %d: toddler: no critical before reaching the pool", seed)
		} else if e.Class != "child" {
			t.Errorf("seed %d: toddler: critical as %q", seed, e.Class)
		}
		// Dad arrives (46.5 s) and stays by the toddler until 60 s: never critical.
		for at := 47.0; at <= 60; at += 0.2 {
			if l := level(guards, "pool", at); l == "critical" {
				t.Errorf("seed %d: critical at %.1f s with an adult next to the toddler", seed, at)
				break
			}
		}
		// The child runs at the pool from the lawn and stops 0.5 m short (76.4 s): warned
		// by the ETA while still more than a metre away.
		if e, ok := first(events, "pool", "warning", 74, 76.4); !ok {
			t.Errorf("seed %d: running child: no warning while running", seed)
		} else if e.Distance == nil || *e.Distance < 1 || e.ETA == nil {
			t.Errorf("seed %d: running child: warning at %v m eta %v, want > 1 m by ETA", seed, e.Distance, e.ETA)
		}
		// The crawling toddler: warning before reaching 1.5 m (t ≈ 102 s); as a child with
		// the pose (without it a crawler has no height: undecided, which warns all the same).
		if e, ok := first(events, "pool", "warning", 88, 108); !ok {
			t.Errorf("seed %d: crawler: no warning", seed)
		} else if pose && e.Class != "child" {
			t.Errorf("seed %d: crawler: warning as %q", seed, e.Class)
		}
		// Mum walks in (120 s) and crouches at the pool's edge 127–140 s: never above
		// notice (from 124 s: the crawler's alert holds 10 s after it walked off at 112 s).
		for at := 124.0; at <= 140; at += 0.2 {
			if l := level(guards, "pool", at); levels[l] > levels["notice"] {
				t.Errorf("seed %d: pool %s at %.1f s for an adult cleaning it", seed, l, at)
				break
			}
		}
		// Child2 at the barbecue (136–144 s): warning.
		if _, ok := first(events, "bbq", "warning", 132, 144); !ok {
			t.Errorf("seed %d: child2: no barbecue warning", seed)
		}
		// Warnings and criticals are for children only: adults never raise them.
		for _, e := range events {
			if e.Type == scene.EventZoneApproach && levels[e.Level] >= levels["warning"] && e.Class == "adult" {
				t.Errorf("seed %d: %s for an adult: %v", seed, e.Level, e)
			}
		}
		// Six people; a few broken tracks are fine (they continue the person), dozens
		// would mean the tracker can't follow children.
		if people > 9 {
			t.Errorf("seed %d: %d person tracks for 6 people", seed, people)
		}
		t.Logf("seed %d: %d person tracks, %d events", seed, people, len(events))
	}
}
