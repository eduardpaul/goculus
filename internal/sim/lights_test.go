package sim_test

import (
	"math/rand/v2"
	"slices"
	"testing"
	"time"

	"gopkg.in/yaml.v3"

	"github.com/eduardpaul/goculus/internal/config"
	"github.com/eduardpaul/goculus/internal/detect"
	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/scene"
	"github.com/eduardpaul/goculus/internal/sim"
	"github.com/eduardpaul/goculus/internal/track"
)

type pointAt struct {
	t float64
	scene.PointState
}

// playPoints runs a scene through the simulated detector, the tracker and the scene, and
// returns every light level published, with its time in seconds.
func playPoints(t *testing.T, sc *sim.Scene, seed uint64) []pointAt {
	t.Helper()
	rng := rand.New(rand.NewPCG(seed, 9))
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
	base := time.Date(2026, 6, 1, 22, 0, 0, 0, time.UTC)
	var out []pointAt
	for i := range sc.Frames() {
		ts := base.Add(time.Duration(sc.Time(i) * float64(time.Second)))
		dets := slices.DeleteFunc(sc.Truth(i).Detections(rng, sim.DefaultNoise), func(d detect.Det) bool { return !scn.Keep(d) })
		for _, p := range scn.Update(ts, tr.Update(dets, ts)).Points {
			out = append(out, pointAt{sc.Time(i), p})
		}
	}
	return out
}

// levelAt is a light's level at t (the last published at or before t).
func levelAt(pts []pointAt, name string, t float64) float64 {
	l := 0.0
	for _, p := range pts {
		if p.t > t {
			break
		}
		if p.Point == name {
			l = p.Level
		}
	}
	return l
}

// firstAt is when a light first reaches min after from (-1: never).
func firstAt(pts []pointAt, name string, from, min float64) float64 {
	for _, p := range pts {
		if p.t >= from && p.Point == name && p.Level >= min {
			return p.t
		}
	}
	return -1
}

// enters is when a person's path first enters a light's area (from the truth).
func enters(t *testing.T, sc *sim.Scene, who, light string, from float64) float64 {
	t.Helper()
	var area geom.Polygon
	for _, p := range sc.Points[light].Area {
		area = append(area, geom.Point{X: p[0], Y: p[1]})
	}
	for i := range sc.Frames() {
		tr := sc.Truth(i)
		if tr.T < from {
			continue
		}
		for _, p := range tr.People {
			if p.Name == who && area.Contains(geom.Point{X: p.Ground[0], Y: p.Ground[1]}) {
				return tr.T
			}
		}
	}
	t.Fatalf("%s never enters %s", who, light)
	return 0
}

// The backyard's four lights (examples/synth/backyard.yaml, the plan in
// ~/services/goculus/backyard-lights.md) with a walker, a runner and a "statue".
func TestBackyardLights(t *testing.T) {
	t.Parallel()
	sc := loadBackyard(t)
	at := func(s string) time.Duration { d, _ := time.ParseDuration(s); return d }
	sc.Duration = 60 * time.Second
	sc.People = []sim.Person{
		// out of the back door, along the far (lawn) side of the pool, 12 s at its end, back in
		{Name: "walker", Kind: "adult", Height: 1.75, Path: []sim.Waypoint{
			{T: at("0s"), At: sim.P2{2.5, 0.3}}, {T: at("2s"), At: sim.P2{3.0, 2.5}}, {T: at("4s"), At: sim.P2{5.0, 4.4}},
			{T: at("10s"), At: sim.P2{5.0, 12.0}}, {T: at("22s"), At: sim.P2{5.0, 12.0}}, {T: at("28s"), At: sim.P2{5.0, 4.4}},
			{T: at("30s"), At: sim.P2{3.0, 2.5}}, {T: at("32s"), At: sim.P2{2.5, 0.3}}}},
		// something the detector takes for a person, by the pool, never moving
		{Name: "statue", Kind: "adult", Height: 1.6, Path: []sim.Waypoint{
			{T: 0, At: sim.P2{5.2, 6.5}}, {T: at("60s"), At: sim.P2{5.2, 6.5}}}},
		// a child running from the door to the far end of the pool, 3 m/s
		{Name: "runner", Kind: "child", Height: 1.2, Path: []sim.Waypoint{
			{T: at("45s"), At: sim.P2{2.5, 0.3}}, {T: at("46.2s"), At: sim.P2{3.5, 3.6}},
			{T: at("49s"), At: sim.P2{5.0, 12.0}}, {T: at("52s"), At: sim.P2{5.0, 12.0}}}},
	}
	if err := sc.Init(); err != nil {
		t.Fatal(err)
	}
	pts := playPoints(t, sc, 1)

	// Appearing at the door: the light comes up once the tracker has confirmed the walker
	// and seen them move (two frames and a few more: about a second, plus the camera's and
	// Zigbee's delays in real life).
	if up := firstAt(pts, "luz-jardin", 0, 0.5); up < 0 || up > 1.5 {
		t.Errorf("door light at 0.5 at %.1f s after the walker appeared", up)
	} else {
		t.Logf("door light at 0.5 %.1f s after the walker appeared", up)
	}
	// Each light rises before the walker gets to its stretch (look-ahead, fade).
	for _, light := range []string{"luz-jardin-paso", "luz-piscina-1", "luz-piscina-2"} {
		in := enters(t, sc, "walker", light, 0)
		up := firstAt(pts, light, 0, 0.5)
		t.Logf("%s: walker enters at %.1f s, light at 0.5 at %.1f s", light, in, up)
		if up < 0 || in-up < 0.5 {
			t.Errorf("%s: at 0.5 at %.1f s, the walker enters at %.1f s: want half a second ahead at least", light, up, in)
		}
	}
	// Walking along the far side of the pool lights it fully (an area, not a spot).
	for light, when := range map[string]float64{"luz-piscina-1": 6.5, "luz-piscina-2": 9.5} {
		if l := levelAt(pts, light, when); l != 1 {
			t.Errorf("%s at %.1f s (walker on the far side): level %.2f, want 1", light, when, l)
		}
	}
	// Standing 12 s at the end of the pool: steady, full.
	for ts := 10.5; ts <= 22; ts += 0.2 {
		if l := levelAt(pts, "luz-piscina-2", ts); l != 1 {
			t.Errorf("luz-piscina-2 at %.1f s with the walker standing in it: %.2f", ts, l)
			break
		}
	}
	// Back at the door: its light rises before arriving.
	if back, up := enters(t, sc, "walker", "luz-jardin", 25), firstAt(pts, "luz-jardin", 25, 0.5); up < 0 || back-up < 0.5 {
		t.Errorf("door light at 0.5 at %.1f s, walker back at %.1f s", up, back)
	}
	// After the walker went in (32 s), everything is off within the hold (8 s) and a bit;
	// the statue (by the pool all along, never moving) lights nothing.
	for _, light := range []string{"luz-jardin", "luz-jardin-paso", "luz-piscina-1", "luz-piscina-2"} {
		for ts := 42.0; ts < 45; ts += 0.2 {
			if l := levelAt(pts, light, ts); l != 0 {
				t.Errorf("%s at %.1f s (only the statue in the yard): %.2f", light, ts, l)
				break
			}
		}
	}
	// The runner: the far light is up before they get there.
	if in, up := enters(t, sc, "runner", "luz-piscina-2", 45), firstAt(pts, "luz-piscina-2", 45, 0.5); up < 0 || in-up < 0 {
		t.Errorf("runner reaches luz-piscina-2 at %.1f s, its light at 0.5 at %.1f s", in, up)
	} else {
		t.Logf("runner: luz-piscina-2 at 0.5 %.1f s before they get there", in-up)
	}
}
