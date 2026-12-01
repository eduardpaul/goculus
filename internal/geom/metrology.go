package geom

import (
	"errors"
	"fmt"
	"math"
)

// VerticalRef is a vertical edge of known height standing on the ground, as seen in the
// image: a wall corner, a post, a door frame.
type VerticalRef struct {
	Bottom, Top Point   // image, normalized (0–1)
	Height      float64 // metres
}

// Metrology measures heights of things standing on the ground from one image (single-view
// metrology, Criminisi et al. 2000): the ground's vanishing line (the horizon) comes from
// the ground homography, the vertical vanishing point from the vertical references (2 or
// more; with 1, verticals are assumed vertical in the image), and the scale from their
// known heights. Then for a foot b and a top t:
//
//	height = |b × t| / (α · |l·b| · |v × t|)
//
// with l the normalized horizon line, v the vertical vanishing point, α the scale.
type Metrology struct {
	aspect float64    // image width / height: x is scaled by it so both axes share a unit
	l, v   [3]float64 // horizon line (normalized), vertical vanishing point
	alpha  float64
}

// ErrNoVerticals is returned when no vertical reference is given.
var ErrNoVerticals = errors.New("geom: heights need at least one vertical reference")

// NewMetrology prepares height measurement. toGround is the image→ground homography
// (normalized image coordinates). It returns each reference's height as measured back,
// so bad references show.
func NewMetrology(toGround Homography, aspect float64, refs []VerticalRef) (*Metrology, []float64, error) {
	if len(refs) == 0 {
		return nil, nil, ErrNoVerticals
	}
	if aspect <= 0 {
		aspect = 1
	}
	m := &Metrology{aspect: aspect}
	// Horizon: the image line mapping to infinity, h6·x + h7·y + 1 = 0, with x = X/aspect.
	l := [3]float64{toGround[6] / aspect, toGround[7], 1}
	n := math.Hypot(l[0], l[1])
	if n < 1e-12 {
		return nil, nil, errors.New("geom: the ground homography has no horizon (camera looking straight down?)")
	}
	m.l = [3]float64{l[0] / n, l[1] / n, l[2] / n}

	if len(refs) == 1 {
		m.v = [3]float64{0, 1, 0} // verticals assumed vertical in the image
	} else {
		// The point closest to every reference's line: the smallest eigenvector of Σ L·Lᵀ.
		var s [3][3]float64
		for _, r := range refs {
			ln := cross(m.hom(r.Bottom), m.hom(r.Top))
			k := math.Hypot(ln[0], ln[1])
			if k < 1e-12 {
				return nil, nil, fmt.Errorf("geom: a vertical reference has its bottom on its top")
			}
			for i := range 3 {
				for j := range 3 {
					s[i][j] += ln[i] * ln[j] / (k * k)
				}
			}
		}
		m.v = smallestEigen(s)
	}

	var sum float64
	for _, r := range refs {
		if r.Height <= 0 {
			return nil, nil, errors.New("geom: a vertical reference has no height")
		}
		sum += m.raw(r.Bottom, r.Top) / r.Height
	}
	m.alpha = sum / float64(len(refs))
	back := make([]float64, len(refs))
	for i, r := range refs {
		back[i] = m.Height(r.Bottom, r.Top)
	}
	return m, back, nil
}

// Height is the height (metres) of something standing on the ground with its foot at
// bottom and its top at top (image, normalized).
func (m *Metrology) Height(bottom, top Point) float64 {
	if m.alpha == 0 {
		return 0
	}
	return m.raw(bottom, top) / m.alpha
}

// Top is where the top of something height metres tall standing at bottom shows in the
// image (normalized): the point up the vertical through bottom whose Height is height. ok
// is false when it can't be seen (at or above the horizon). calibrate draws it as a ruler.
func (m *Metrology) Top(bottom Point, height float64) (Point, bool) {
	if m.alpha == 0 || height <= 0 {
		return Point{}, false
	}
	b := m.hom(bottom)
	// Up the vertical through b: towards v, or away from it, whichever goes up the image.
	var dx, dy float64
	if math.Abs(m.v[2]) < 1e-12 {
		dx, dy = m.v[0], m.v[1]
	} else {
		dx, dy = m.v[0]/m.v[2]-b[0], m.v[1]/m.v[2]-b[1]
	}
	if dy > 0 {
		dx, dy = -dx, -dy
	}
	n := math.Hypot(dx, dy)
	if n < 1e-12 {
		return Point{}, false
	}
	dx, dy = dx/n, dy/n
	at := func(s float64) Point { return Point{X: (b[0] + s*dx) / m.aspect, Y: b[1] + s*dy} }
	lo, hi := 0.0, 0.05
	for m.Height(bottom, at(hi)) < height { // the height grows up the line, to the horizon
		if hi > 10 {
			return Point{}, false
		}
		lo, hi = hi, hi*2
	}
	for range 60 {
		mid := (lo + hi) / 2
		if m.Height(bottom, at(mid)) < height {
			lo = mid
		} else {
			hi = mid
		}
	}
	return at((lo + hi) / 2), true
}

// HeightToRow is the height of something standing at bottom whose top shows on image row
// topY (normalized): the top is taken on the vertical through bottom, not straight above
// it. A box's top-centre is straight above its bottom-centre, while a person near the edge
// of a wide view leans with the converging verticals: their head isn't there.
func (m *Metrology) HeightToRow(bottom Point, topY float64) float64 {
	b := m.hom(bottom)
	// The vertical through b (towards v), at row topY.
	var dx, dy float64
	if math.Abs(m.v[2]) < 1e-12 {
		dx, dy = m.v[0], m.v[1]
	} else {
		dx, dy = m.v[0]/m.v[2]-b[0], m.v[1]/m.v[2]-b[1]
	}
	if math.Abs(dy) < 1e-12 {
		return 0
	}
	s := (topY - b[1]) / dy
	return m.Height(bottom, Point{X: (b[0] + s*dx) / m.aspect, Y: topY})
}

// raw is |b × t| / (|l·b| · |v × t|): the height up to the scale α.
func (m *Metrology) raw(bottom, top Point) float64 {
	b, t := m.hom(bottom), m.hom(top)
	lb := math.Abs(dot(m.l, b))
	vt := norm(cross(m.v, t))
	if lb < 1e-12 || vt < 1e-12 {
		return 0
	}
	return norm(cross(b, t)) / (lb * vt)
}

func (m *Metrology) hom(p Point) [3]float64 { return [3]float64{p.X * m.aspect, p.Y, 1} }

func cross(a, b [3]float64) [3]float64 {
	return [3]float64{a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]}
}

func dot(a, b [3]float64) float64 { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }
func norm(a [3]float64) float64   { return math.Sqrt(dot(a, a)) }

// smallestEigen returns the unit eigenvector of a symmetric 3×3 matrix with the smallest
// eigenvalue (Jacobi rotations).
func smallestEigen(a [3][3]float64) [3]float64 {
	v := [3][3]float64{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}
	for range 50 {
		// largest off-diagonal element
		p, q := 0, 1
		if math.Abs(a[0][2]) > math.Abs(a[p][q]) {
			p, q = 0, 2
		}
		if math.Abs(a[1][2]) > math.Abs(a[p][q]) {
			p, q = 1, 2
		}
		if math.Abs(a[p][q]) < 1e-15 {
			break
		}
		theta := (a[q][q] - a[p][p]) / (2 * a[p][q])
		t := math.Copysign(1, theta) / (math.Abs(theta) + math.Sqrt(theta*theta+1))
		c := 1 / math.Sqrt(t*t+1)
		s := t * c
		for k := range 3 { // a ← Jᵀ a J
			akp, akq := a[k][p], a[k][q]
			a[k][p], a[k][q] = c*akp-s*akq, s*akp+c*akq
		}
		for k := range 3 {
			apk, aqk := a[p][k], a[q][k]
			a[p][k], a[q][k] = c*apk-s*aqk, s*apk+c*aqk
		}
		for k := range 3 { // v ← v J
			vkp, vkq := v[k][p], v[k][q]
			v[k][p], v[k][q] = c*vkp-s*vkq, s*vkp+c*vkq
		}
	}
	best := 0
	for i := 1; i < 3; i++ {
		if a[i][i] < a[best][best] {
			best = i
		}
	}
	return [3]float64{v[0][best], v[1][best], v[2][best]}
}
