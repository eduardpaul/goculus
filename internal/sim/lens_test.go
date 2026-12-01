package sim_test

import (
	"math"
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

// groundErrors places a person at every half metre of the yard (inside the marks' span)
// and returns how far the scene puts them, through the installer's config with or
// without the lens lines.
func groundErrors(t *testing.T, withLens bool) []float64 {
	t.Helper()
	sc := loadBackyard(t)
	sc.Camera.K1, sc.Camera.K2 = -0.3, 0.06 // a strong wide lens
	if err := sc.Init(); err != nil {
		t.Fatal(err)
	}
	cfgMap := sc.Config(rand.New(rand.NewPCG(4, 2)), "backyard")
	if !withLens {
		delete(cfgMap["cameras"].(map[string]any)["backyard"].(map[string]any), "lens")
	}
	b, err := yaml.Marshal(cfgMap)
	if err != nil {
		t.Fatal(err)
	}
	f, err := config.Parse(b)
	if err != nil {
		t.Fatal(err)
	}
	scn, err := scene.New(f.Cameras["backyard"].Scene("backyard", 16.0/9))
	if err != nil {
		t.Fatal(err)
	}
	var errs []float64
	id := 0
	ts := time.Unix(0, 0)
	for x := 0.5; x <= 9; x += 0.5 {
		for y := 1.5; y <= 12.5; y += 0.5 {
			px, py, _, ok := sc.Camera.Project(vec(x, y, 0))
			if !ok || px < 0.02 || px > 0.98 || py < 0.02 || py > 0.98 {
				continue
			}
			id++
			ts = ts.Add(time.Second)
			out := scn.Update(ts, track.Result{Tracks: []track.Track{{ID: id, Label: "person", State: track.StateTracked, First: ts, Last: ts,
				Box: detect.Det{Label: "person", X1: float32(px - 0.01), X2: float32(px + 0.01), Y1: float32(py - 0.1), Y2: float32(py)}}}})
			for _, o := range out.Objects {
				if o.ID == id && o.Ground != nil {
					errs = append(errs, math.Hypot(o.Ground.X-x, o.Ground.Y-y))
				}
			}
		}
	}
	slices.Sort(errs)
	return errs
}

// The lens lines in the config straighten the camera's view for every ground position the
// scene reports: with a strong wide lens, positions go from up to half a metre off to a
// few centimetres.
func TestLensGroundPositions(t *testing.T) {
	t.Parallel()
	with, without := groundErrors(t, true), groundErrors(t, false)
	q := func(v []float64, p float64) float64 { return v[int(p*float64(len(v)-1))] }
	t.Logf("ground error without the lens %.0f/%.0f cm, with %.1f/%.1f cm (median/worst), %d positions",
		100*q(without, .5), 100*q(without, 1), 100*q(with, .5), 100*q(with, 1), len(with))
	if q(with, .5) > 0.03 || q(with, 1) > 0.12 {
		t.Errorf("with the lens: %.1f cm median, %.1f worst", 100*q(with, .5), 100*q(with, 1))
	}
	if q(without, 1) < 0.2 {
		t.Errorf("without the lens only %.1f cm worst: the test doesn't test the lens", 100*q(without, 1))
	}
}

func loadBackyard(t *testing.T) *sim.Scene {
	t.Helper()
	sc, err := sim.Load("../../examples/synth/backyard.yaml")
	if err != nil {
		t.Fatal(err)
	}
	return sc
}

func vec(x, y, z float64) sim.Vec3 { return sim.Vec3{X: x, Y: y, Z: z} }
