package geom

import (
	"errors"
	"math"
	"testing"
)

func TestContains(t *testing.T) {
	t.Parallel()
	// A concave "L": the notch (0.75, 0.25) is outside.
	l := Polygon{{0, 0}, {0.5, 0}, {0.5, 0.5}, {1, 0.5}, {1, 1}, {0, 1}}
	tests := []struct {
		p    Point
		want bool
	}{
		{Point{0.25, 0.25}, true}, {Point{0.75, 0.75}, true}, {Point{0.75, 0.25}, false},
		{Point{1.5, 0.5}, false}, {Point{-0.1, 0.5}, false},
	}
	for _, tt := range tests {
		if got := l.Contains(tt.p); got != tt.want {
			t.Errorf("Contains(%v) = %v, want %v", tt.p, got, tt.want)
		}
	}
	if (Polygon{{0, 0}, {1, 0}}).Validate() == nil || (Polygon{{0, 0}, {1, 0}, {0, 2}}).Validate() == nil || l.Validate() != nil {
		t.Fatal("Validate")
	}
}

// A camera looking down a 6 m × 9 m lawn: the near edge spans the image, the far edge is
// narrower and higher up (perspective).
var (
	lawnImage  = []Point{{0.08, 0.95}, {0.93, 0.96}, {0.78, 0.42}, {0.21, 0.43}}
	lawnGround = []Point{{0, 0}, {6, 0}, {6, 9}, {0, 9}}
)

func TestFitHomographyExact(t *testing.T) {
	t.Parallel()
	h, rms, err := FitHomography(lawnImage, lawnGround)
	if err != nil || rms > 1e-9 {
		t.Fatalf("fit: rms %v, %v", rms, err)
	}
	for i, p := range lawnImage {
		g, ok := h.Apply(p)
		if !ok || Dist(g, lawnGround[i]) > 1e-6 {
			t.Fatalf("point %d → %v, want %v", i, g, lawnGround[i])
		}
	}
	// Perspective: the same image step covers more ground far away than near.
	near0, _ := h.Apply(Point{0.5, 0.90})
	near1, _ := h.Apply(Point{0.5, 0.85})
	far0, _ := h.Apply(Point{0.5, 0.50})
	far1, _ := h.Apply(Point{0.5, 0.45})
	if Dist(far0, far1) <= 1.5*Dist(near0, near1) {
		t.Fatalf("no perspective: near step %.2f m, far step %.2f m", Dist(near0, near1), Dist(far0, far1))
	}
}

func TestFitHomographyLeastSquares(t *testing.T) {
	t.Parallel()
	exact, _, _ := FitHomography(lawnImage, lawnGround)
	// A fifth point, measured 5 cm off.
	src := append(append([]Point{}, lawnImage...), Point{0.5, 0.6})
	g, _ := exact.Apply(Point{0.5, 0.6})
	dst := append(append([]Point{}, lawnGround...), Point{g.X + 0.05, g.Y})
	_, rms, err := FitHomography(src, dst)
	if err != nil || rms <= 0 || rms > 0.05 {
		t.Fatalf("rms %v, %v", rms, err)
	}
}

func TestFitHomographyDegenerate(t *testing.T) {
	t.Parallel()
	line := []Point{{0, 0}, {0.25, 0.25}, {0.5, 0.5}, {1, 1}}
	if _, _, err := FitHomography(line, lawnGround); !errors.Is(err, ErrDegenerate) {
		t.Fatalf("collinear: %v", err)
	}
	if _, _, err := FitHomography(lawnImage[:3], lawnGround[:3]); !errors.Is(err, ErrDegenerate) {
		t.Fatalf("3 points: %v", err)
	}
}

func TestDist(t *testing.T) {
	t.Parallel()
	if d := Dist(Point{0, 0}, Point{3, 4}); math.Abs(d-5) > 1e-12 {
		t.Fatal(d)
	}
}
