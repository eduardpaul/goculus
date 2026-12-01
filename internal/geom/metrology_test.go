package geom_test

import (
	"math"
	"math/rand/v2"
	"testing"

	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/sim"
)

// camera is the synthetic backyard's camera: high, tilted down, wide (verticals converge).
func camera(t *testing.T, k1 float64) *sim.Camera {
	t.Helper()
	sc := sim.Scene{Camera: sim.Camera{PosY: []float64{0.8, -0.8, 5}, LookY: []float64{5.5, 7, 0},
		HFOV: 105, Width: 1280, Height: 720, K1: k1}}
	if err := sc.Init(); err != nil {
		t.Fatal(err)
	}
	return &sc.Camera
}

func project(c *sim.Camera, x, y, z float64) geom.Point {
	px, py, _, _ := c.Project(sim.Vec3{X: x, Y: y, Z: z})
	return geom.Point{X: px, Y: py}
}

// metrology calibrates like an installer: 5 ground marks and 3 verticals, with tape and
// reading errors when noisy.
func metrology(t *testing.T, c *sim.Camera, noisy bool) *geom.Metrology {
	t.Helper()
	rng := rand.New(rand.NewPCG(3, 4))
	tape, click := 0.0, 0.0
	if noisy {
		tape, click = 0.02, 0.0015
	}
	n := func(sd float64) float64 { return rng.NormFloat64() * sd }
	marks := [][2]float64{{0, 4.1}, {5, 4.1}, {5, 13.2}, {0, 13.2}, {8.4, 2.4}}
	var img, gnd []geom.Point
	for _, m := range marks {
		p := project(c, m[0], m[1], 0)
		img = append(img, geom.Point{X: p.X + n(click), Y: p.Y + n(click)})
		gnd = append(gnd, geom.Point{X: m[0] + n(tape), Y: m[1] + n(tape)})
	}
	h, _, err := geom.FitHomography(img, gnd)
	if err != nil {
		t.Fatal(err)
	}
	var refs []geom.VerticalRef
	for _, v := range [][3]float64{{0, 15, 2.4}, {5.5, 13.3, 2.5}, {9.2, 12.3, 2.3}} {
		b, tp := project(c, v[0], v[1], 0), project(c, v[0], v[1], v[2])
		refs = append(refs, geom.VerticalRef{
			Bottom: geom.Point{X: b.X + n(click), Y: b.Y + n(click)},
			Top:    geom.Point{X: tp.X + n(click), Y: tp.Y + n(click)},
			Height: v[2] + n(tape),
		})
	}
	m, back, err := geom.NewMetrology(h, 16.0/9, refs)
	if err != nil {
		t.Fatal(err)
	}
	for i, b := range back {
		if math.Abs(b-refs[i].Height) > 0.1 {
			t.Errorf("reference %d measures %.2f m, is %.2f m", i, b, refs[i].Height)
		}
	}
	return m
}

func TestHeights(t *testing.T) {
	t.Parallel()
	for _, noisy := range []bool{false, true} {
		c := camera(t, 0)
		m := metrology(t, c, noisy)
		tol := 0.01
		if noisy {
			tol = 0.08 // a few cm of tape, ~2 px of reading
		}
		// People of 0.85, 1.15 and 1.78 m across the yard, near and far.
		for _, h := range []float64{0.85, 1.15, 1.78} {
			for _, at := range [][2]float64{{2.6, 4.9}, {7, 12.5}, {6, 3}, {3, 1}, {5.4, 7.2}} {
				got := m.Height(project(c, at[0], at[1], 0), project(c, at[0], at[1], h))
				if math.Abs(got-h) > tol {
					t.Errorf("noisy=%v: %.2f m tall at %v measures %.3f m", noisy, h, at, got)
				}
			}
		}
	}
}

// With barrel distortion (wide lens) the plane model is off; heights stay usable near the
// centre. This documents the error rather than hiding it.
func TestHeightsWithDistortion(t *testing.T) {
	t.Parallel()
	c := camera(t, -0.08)
	m := metrology(t, c, false)
	worst := 0.0
	for _, at := range [][2]float64{{2.6, 4.9}, {7, 12.5}, {6, 3}, {5.4, 7.2}} {
		got := m.Height(project(c, at[0], at[1], 0), project(c, at[0], at[1], 1.0))
		worst = max(worst, math.Abs(got-1.0))
	}
	t.Logf("barrel k1=-0.08: worst height error %.0f cm for a 1 m person", 100*worst)
	if worst > 0.25 {
		t.Fatalf("worst error %.2f m", worst)
	}
}

// Top is the inverse of Height: the top of a 1.7 m person lands where the camera sees it.
func TestTop(t *testing.T) {
	t.Parallel()
	c := camera(t, 0)
	m := metrology(t, c, false)
	for _, at := range [][2]float64{{2.6, 4.9}, {7, 12.5}, {6, 3}, {3, 1}} {
		got, ok := m.Top(project(c, at[0], at[1], 0), 1.7)
		want := project(c, at[0], at[1], 1.7)
		if !ok || geom.Dist(got, want) > 0.002 {
			t.Errorf("top at %v: %v (ok %v), want %v", at, got, ok, want)
		}
	}
	if _, ok := m.Top(project(c, 5, 8, 0), 50); ok {
		t.Error("a 50 m pole's top is above the horizon, yet ok")
	}
}

// A person near the edge of the wide view leans with the converging verticals: their head
// isn't above their feet in the image. HeightToRow measures up the true vertical to the
// box's top row and stays right where the box's centre line is 15 cm off.
func TestHeightToRow(t *testing.T) {
	t.Parallel()
	c := camera(t, 0)
	m := metrology(t, c, false)
	for _, at := range [][2]float64{{9, 1.5}, {8.5, 2.5}, {0.5, 9}} {
		foot, head := project(c, at[0], at[1], 0), project(c, at[0], at[1], 1.78)
		cx := (foot.X + head.X) / 2 // a thin pole's box: its centre line is between them
		boxed := m.Height(geom.Point{X: cx, Y: foot.Y}, geom.Point{X: cx, Y: head.Y})
		got := m.HeightToRow(foot, head.Y)
		if math.Abs(got-1.78) > 0.02 {
			t.Errorf("at %v: %.3f m, want 1.78 (box centre line: %.3f)", at, got, boxed)
		}
	}
}

func TestMetrologyErrors(t *testing.T) {
	t.Parallel()
	h, _, _ := geom.FitHomography([]geom.Point{{X: 0, Y: 1}, {X: 1, Y: 1}, {X: 0.8, Y: 0.4}, {X: 0.2, Y: 0.4}},
		[]geom.Point{{X: 0, Y: 0}, {X: 6, Y: 0}, {X: 6, Y: 9}, {X: 0, Y: 9}})
	if _, _, err := geom.NewMetrology(h, 1, nil); err == nil {
		t.Fatal("no references accepted")
	}
	if _, _, err := geom.NewMetrology(h, 1, []geom.VerticalRef{{Bottom: geom.Point{X: 0.5, Y: 0.5}, Top: geom.Point{X: 0.5, Y: 0.3}}}); err == nil {
		t.Fatal("zero height accepted")
	}
}
