package edge_test

import (
	"math"
	"math/rand/v2"
	"slices"
	"testing"

	"github.com/eduardpaul/goculus/internal/edge"
	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/sim"
)

// On the synthetic backyard's picture, a few rough clicks (2 px off) along each straight
// thing (fence tops, pool edges, the patio's edge, the back wall's top) snap to the edges
// within a pixel, and the lens fitted from them is right: as good as or better than 15
// careful clicks per line.
func TestSnapFindsTheLens(t *testing.T) {
	t.Parallel()
	for _, tc := range []struct {
		name   string
		k1, k2 float64 // the sim's coefficients
		wantK1 float64 // the same lens in geom.Lens's units
		clicks int
	}{
		{"mild lens, 3 clicks", -0.1, 0, -0.215, 3},
		{"strong lens, 5 clicks", -0.3, 0.06, -0.645, 5},
	} {
		t.Run(tc.name, func(t *testing.T) {
			t.Parallel()
			sc, err := sim.Load("../../examples/synth/backyard.yaml")
			if err != nil {
				t.Fatal(err)
			}
			sc.Camera.K1, sc.Camera.K2, sc.People = tc.k1, tc.k2, nil
			if err := sc.Init(); err != nil {
				t.Fatal(err)
			}
			g := edge.NewGray(sc.Background())
			c := &sc.Camera
			W, H := float64(c.Width), float64(c.Height)
			rng := rand.New(rand.NewPCG(1, 2))
			project := func(v [3]float64) (geom.Point, bool) {
				x, y, _, ok := c.Project(sim.Vec3{X: v[0], Y: v[1], Z: v[2]})
				return geom.Point{X: x, Y: y}, ok && x > 0.01 && x < 0.99 && y > 0.01 && y < 0.99
			}
			var lines [][]geom.Point
			var off []float64
			for _, l := range sc.Marks.Lines {
				// the edge as the camera sees it (dense), within the picture
				var seen []geom.Point
				for i := range 400 {
					f := float64(i) / 399
					if p, ok := project([3]float64{l[0][0] + f*(l[1][0]-l[0][0]), l[0][1] + f*(l[1][1]-l[0][1]), l[0][2] + f*(l[1][2]-l[0][2])}); ok {
						seen = append(seen, p)
					}
				}
				if len(seen) < 20 {
					continue
				}
				// clicks spread evenly along it as seen (not along the fence: near the camera
				// a metre of fence is half the picture), 2 px off
				cum := []float64{0}
				for i := 1; i < len(seen); i++ {
					cum = append(cum, cum[i-1]+math.Hypot((seen[i].X-seen[i-1].X)*W, (seen[i].Y-seen[i-1].Y)*H))
				}
				var clicks []geom.Point
				for k := range tc.clicks {
					at := (0.03 + 0.94*float64(k)/float64(tc.clicks-1)) * cum[len(cum)-1]
					i, _ := slices.BinarySearch(cum, at)
					p := seen[min(i, len(seen)-1)]
					clicks = append(clicks, geom.Point{X: p.X + rng.NormFloat64()*2/W, Y: p.Y + rng.NormFloat64()*2/H})
				}
				pts := edge.Snap(g, clicks)
				if len(pts) < 8 {
					t.Errorf("line %v: %d points snapped", l, len(pts))
				}
				for _, p := range pts {
					d := math.Inf(1)
					for _, q := range seen {
						d = min(d, math.Hypot((p.X-q.X)*W, (p.Y-q.Y)*H))
					}
					off = append(off, d)
				}
				lines = append(lines, pts)
			}
			slices.Sort(off)
			med, p90 := off[len(off)/2], off[len(off)*9/10]
			l, fit, err := geom.FitLens(lines, W/H, nil, nil)
			if err != nil {
				t.Fatal(err)
			}
			t.Logf("%d points, off the true edges %.2f px median, %.2f p90; lens k1 %.3f k2 %.3f (want k1 %.3f), lines %.1f → %.1f px",
				len(off), med, p90, l.K1, l.K2, tc.wantK1, H*fit.Before, H*fit.After)
			if med > 1 || p90 > 2.5 {
				t.Errorf("snapped points off the edges: %.2f px median, %.2f p90", med, p90)
			}
			if math.Abs(l.K1-tc.wantK1) > 0.05*math.Abs(tc.wantK1)+0.01 {
				t.Errorf("k1 %.3f, want %.3f", l.K1, tc.wantK1)
			}
		})
	}
}

func TestSnapNeedsTwoClicks(t *testing.T) {
	t.Parallel()
	sc, err := sim.Load("../../examples/synth/backyard.yaml")
	if err != nil {
		t.Fatal(err)
	}
	g := edge.NewGray(sc.Background())
	if pts := edge.Snap(g, []geom.Point{{X: 0.5, Y: 0.5}}); pts != nil {
		t.Fatalf("one click: %v", pts)
	}
}
