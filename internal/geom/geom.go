// Package geom has the plane geometry of a camera scene: polygons in image coordinates
// and the homography that maps image points to the ground.
package geom

import (
	"errors"
	"fmt"
	"math"
)

// Point is a position: normalized image coordinates (0–1, origin top-left) or metres on
// the ground, depending on where it comes from.
type Point struct {
	X float64 `json:"x"`
	Y float64 `json:"y"`
}

// Dist is the Euclidean distance between two points.
func Dist(a, b Point) float64 { return math.Hypot(a.X-b.X, a.Y-b.Y) }

// Polygon is a closed polygon (the last point joins the first).
type Polygon []Point

// Contains tells whether p is inside the polygon (even-odd rule).
func (pg Polygon) Contains(p Point) bool {
	in := false
	for i, j := 0, len(pg)-1; i < len(pg); j, i = i, i+1 {
		a, b := pg[i], pg[j]
		if (a.Y > p.Y) != (b.Y > p.Y) && p.X < (b.X-a.X)*(p.Y-a.Y)/(b.Y-a.Y)+a.X {
			in = !in
		}
	}
	return in
}

// Distance is how far p is from the polygon: 0 inside, else to the nearest edge.
func (pg Polygon) Distance(p Point) float64 {
	if pg.Contains(p) {
		return 0
	}
	best := math.Inf(1)
	for i, j := 0, len(pg)-1; i < len(pg); j, i = i, i+1 {
		a, b := pg[j], pg[i]
		dx, dy := b.X-a.X, b.Y-a.Y
		t := 0.0
		if l2 := dx*dx + dy*dy; l2 > 0 {
			t = max(0, min(1, ((p.X-a.X)*dx+(p.Y-a.Y)*dy)/l2))
		}
		best = min(best, Dist(p, Point{X: a.X + t*dx, Y: a.Y + t*dy}))
	}
	return best
}

// Validate checks an image-space polygon: at least 3 points, all within 0–1.
func (pg Polygon) Validate() error {
	if len(pg) < 3 {
		return fmt.Errorf("polygon has %d points, want at least 3", len(pg))
	}
	for i, p := range pg {
		if p.X < 0 || p.X > 1 || p.Y < 0 || p.Y > 1 {
			return fmt.Errorf("point %d (%g, %g) is outside the image (0–1)", i, p.X, p.Y)
		}
	}
	return nil
}

// Homography maps the image plane to the ground plane:
// (x, y) → ((h0·x + h1·y + h2) / w, (h3·x + h4·y + h5) / w), w = h6·x + h7·y + 1.
type Homography [8]float64

// ErrDegenerate is returned by FitHomography when the points don't determine a plane
// mapping (fewer than 4, or 3 of them in a line).
var ErrDegenerate = errors.New("geom: points don't determine a homography (need 4, no 3 in a line)")

// FitHomography finds the homography taking each src point to its dst point: exactly
// for 4 points, least squares for more. rms is the root-mean-square error at the points,
// in dst units.
func FitHomography(src, dst []Point) (h Homography, rms float64, err error) {
	if len(src) != len(dst) || len(src) < 4 {
		return h, 0, ErrDegenerate
	}
	// Two equations per pair, linear in h:
	//   h0 x + h1 y + h2 − h6 x X − h7 y X = X
	//   h3 x + h4 y + h5 − h6 x Y − h7 y Y = Y
	// Solved through the normal equations AᵀA h = Aᵀb.
	var ata [8][8]float64
	var atb [8]float64
	add := func(row [8]float64, b float64) {
		for i := range 8 {
			for j := range 8 {
				ata[i][j] += row[i] * row[j]
			}
			atb[i] += row[i] * b
		}
	}
	for k, s := range src {
		d := dst[k]
		add([8]float64{s.X, s.Y, 1, 0, 0, 0, -s.X * d.X, -s.Y * d.X}, d.X)
		add([8]float64{0, 0, 0, s.X, s.Y, 1, -s.X * d.Y, -s.Y * d.Y}, d.Y)
	}
	sol, ok := solve8(ata, atb)
	if !ok {
		return h, 0, ErrDegenerate
	}
	h = Homography(sol)
	var sum float64
	for k, s := range src {
		p, ok := h.Apply(s)
		if !ok {
			return h, 0, ErrDegenerate
		}
		sum += math.Pow(Dist(p, dst[k]), 2)
	}
	return h, math.Sqrt(sum / float64(len(src))), nil
}

// Apply maps p; ok is false when p maps to infinity (it is on the horizon line).
func (h Homography) Apply(p Point) (Point, bool) {
	w := h[6]*p.X + h[7]*p.Y + 1
	if math.Abs(w) < 1e-12 {
		return Point{}, false
	}
	return Point{(h[0]*p.X + h[1]*p.Y + h[2]) / w, (h[3]*p.X + h[4]*p.Y + h[5]) / w}, true
}

// Side is the homography's denominator at p. Points mapped with a denominator of the
// same sign as the calibration marks' are on the camera's side of the horizon; the others
// are behind it, and their images are mirrored, not real.
func (h Homography) Side(p Point) float64 { return h[6]*p.X + h[7]*p.Y + 1 }

// solve8 solves a·x = b by Gauss–Jordan elimination with partial pivoting.
func solve8(a [8][8]float64, b [8]float64) ([8]float64, bool) {
	for c := range 8 {
		p := c
		for r := c + 1; r < 8; r++ {
			if math.Abs(a[r][c]) > math.Abs(a[p][c]) {
				p = r
			}
		}
		if math.Abs(a[p][c]) < 1e-12 {
			return b, false
		}
		a[c], a[p] = a[p], a[c]
		b[c], b[p] = b[p], b[c]
		for r := range 8 {
			if r == c {
				continue
			}
			f := a[r][c] / a[c][c]
			for j := c; j < 8; j++ {
				a[r][j] -= f * a[c][j]
			}
			b[r] -= f * b[c]
		}
	}
	var x [8]float64
	for i := range 8 {
		x[i] = b[i] / a[i][i]
	}
	return x, true
}
