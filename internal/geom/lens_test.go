package geom_test

import (
	"errors"
	"math"
	"math/rand/v2"
	"slices"
	"testing"

	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/sim"
)

func TestLensRoundTrip(t *testing.T) {
	t.Parallel()
	for _, k := range [][2]float64{{-0.2, 0}, {-0.5, 0.1}, {0.1, 0}} {
		l, err := geom.NewLens(k[0], k[1], 16.0/9)
		if err != nil {
			t.Fatal(k, err)
		}
		for _, p := range []geom.Point{{X: 0.5, Y: 0.5}, {X: 0.1, Y: 0.9}, {X: 0.99, Y: 0.01}, {X: 0.3, Y: 0.6}} {
			if !l.Covers(p) {
				continue
			}
			if q := l.Distort(l.Undistort(p)); geom.Dist(p, q) > 1e-9 {
				t.Errorf("k %v: %v → %v", k, p, q)
			}
		}
	}
	if _, err := geom.NewLens(-3, 0, 16.0/9); !errors.Is(err, geom.ErrLensFolds) {
		t.Fatalf("a folding lens: %v", err)
	}
	var none *geom.Lens
	if p := (geom.Point{X: 0.2, Y: 0.3}); none.Undistort(p) != p || none.Distort(p) != p {
		t.Fatal("a nil lens changed a point")
	}
}

// lensSetup is the synthetic backyard's camera with a lens, an installer's clicks on
// straight lines (fence tops, pool edges, the patio's edge, the back wall's top) and on
// ground marks, all with reading errors.
type lensSetup struct {
	c      *sim.Camera
	lines  [][]geom.Point
	marks  []geom.Point
	ground []geom.Point
}

// Clicks as on calibrate's page: with its loupe, about half a pixel off (σ); 15 points
// along each line. Fewer points or rougher clicks find the lens less exactly (8 points of
// 1 px: K1 off by a quarter, positions up to 14 cm off at the edges).
const (
	clickNoise = 0.0007
	linePoints = 15
)

func newLensSetup(t *testing.T, k1, k2 float64) lensSetup {
	t.Helper()
	sc := sim.Scene{Camera: sim.Camera{PosY: []float64{0.8, -0.8, 5}, LookY: []float64{5.5, 7, 0},
		HFOV: 105, Width: 1280, Height: 720, K1: k1, K2: k2}}
	if err := sc.Init(); err != nil {
		t.Fatal(err)
	}
	s := lensSetup{c: &sc.Camera}
	rng := rand.New(rand.NewPCG(11, 12))
	n := func(sd float64) float64 { return rng.NormFloat64() * sd }
	click := func(x, y, z float64) (geom.Point, bool) {
		px, py, _, ok := s.c.Project(sim.Vec3{X: x, Y: y, Z: z})
		return geom.Point{X: px + n(clickNoise), Y: py + n(clickNoise)}, ok && px > 0.005 && px < 0.995 && py > 0.005 && py < 0.995
	}
	for _, l := range [][2][3]float64{
		{{0, 0.5, 2.4}, {0, 15, 2.4}}, {{9.5, 0.5, 2.2}, {9.5, 13.3, 2.2}},
		{{0.6, 4.6, 0}, {0.6, 12.8, 0}}, {{4.6, 4.6, 0}, {4.6, 12.8, 0}},
		{{0, 4.1, 0}, {9.5, 4.1, 0}}, {{0, 15, 2.4}, {5.5, 15, 2.4}},
	} {
		var pts []geom.Point
		for i := range linePoints {
			f := float64(i) / float64(linePoints-1)
			if p, ok := click(l[0][0]+f*(l[1][0]-l[0][0]), l[0][1]+f*(l[1][1]-l[0][1]), l[0][2]+f*(l[1][2]-l[0][2])); ok {
				pts = append(pts, p)
			}
		}
		s.lines = append(s.lines, pts)
	}
	for _, m := range [][2]float64{{0, 4.1}, {5, 4.1}, {5, 13.2}, {0, 13.2}, {8.4, 2.4}, {3, 1.2}, {9.5, 13}} {
		p, _ := click(m[0], m[1], 0)
		s.marks = append(s.marks, p)
		s.ground = append(s.ground, geom.Point{X: m[0] + n(0.02), Y: m[1] + n(0.02)})
	}
	return s
}

// groundError fits the ground homography on the (undistorted) marks and returns the
// median and worst position error over the area the marks span (beyond it the ground
// calibration extrapolates: that's for more marks to fix, not the lens), metres.
func (s lensSetup) groundError(t *testing.T, l *geom.Lens) (float64, float64) {
	t.Helper()
	u := make([]geom.Point, len(s.marks))
	for i, p := range s.marks {
		u[i] = l.Undistort(p)
	}
	h, _, err := geom.FitHomography(u, s.ground)
	if err != nil {
		t.Fatal(err)
	}
	var errs []float64
	for x := 0.5; x <= 9; x += 0.5 {
		for y := 1.5; y <= 12.5; y += 0.5 {
			px, py, _, ok := s.c.Project(sim.Vec3{X: x, Y: y})
			if !ok || px < 0 || px > 1 || py < 0 || py > 1 {
				continue
			}
			g, _ := h.Apply(l.Undistort(geom.Point{X: px, Y: py}))
			errs = append(errs, math.Hypot(g.X-x, g.Y-y))

		}
	}
	slices.Sort(errs)
	return errs[len(errs)/2], errs[len(errs)-1]
}

// From clicked straight lines, the lens is found well enough that ground positions are
// within a few centimetres across the yard, where without it they're off by up to a metre.
func TestFitLens(t *testing.T) {
	t.Parallel()
	for _, tc := range []struct {
		name   string
		k1, k2 float64
	}{{"mild", -0.1, 0}, {"medium", -0.14, 0}, {"strong", -0.3, 0.06}} {
		t.Run(tc.name, func(t *testing.T) {
			t.Parallel()
			s := newLensSetup(t, tc.k1, tc.k2)
			l, fit, err := geom.FitLens(s.lines, 16.0/9, s.marks, s.ground)
			if err != nil {
				t.Fatal(err)
			}
			med0, worst0 := s.groundError(t, nil)
			med, worst := s.groundError(t, l)
			t.Logf("k1 %.3f k2 %.3f; lines %.1f → %.1f px off straight; ground: without %.0f/%.0f cm, with %.1f/%.1f cm (median/worst)",
				l.K1, l.K2, 720*fit.Before, 720*fit.After, 100*med0, 100*worst0, 100*med, 100*worst)
			if fit.After >= fit.Before || 720*fit.After > 2 {
				t.Errorf("lines not straightened: %.2f → %.2f px", 720*fit.Before, 720*fit.After)
			}
			if worst > 0.09 || med > 0.03 {
				t.Errorf("ground error %.1f cm median, %.1f worst", 100*med, 100*worst)
			}
		})
	}
	if _, _, err := geom.FitLens([][]geom.Point{{{X: 0, Y: 0}, {X: 1, Y: 1}, {X: 0.5, Y: 0.5}}}, 1, nil, nil); err == nil {
		t.Fatal("one line accepted")
	}
}

// Part of a line snapped onto a neighbouring edge (6 px off) is left out of the fit.
func TestFitLensDropsStrayPoints(t *testing.T) {
	t.Parallel()
	s := newLensSetup(t, -0.14, 0)
	ln := s.lines[2]
	for i := range len(ln) / 3 {
		ln[i].Y += 6.0 / 720
	}
	l, fit, err := geom.FitLens(s.lines, 16.0/9, nil, nil)
	if err != nil {
		t.Fatal(err)
	}
	med, worst := s.groundError(t, l)
	t.Logf("dropped %d; k1 %.3f; ground %.1f/%.1f cm", fit.Dropped, l.K1, 100*med, 100*worst)
	if fit.Dropped < len(ln)/3-1 || worst > 0.09 {
		t.Fatalf("dropped %d of %d stray points; ground worst %.1f cm", fit.Dropped, len(ln)/3, 100*worst)
	}
}
