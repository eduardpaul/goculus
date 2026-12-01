package geom

import (
	"errors"
	"fmt"
	"math"
	"slices"
)

// Lens is a wide lens's radial distortion. A point at distance r from the image centre
// (in image heights, with x scaled by the aspect so both axes share the unit) shows at
// r·(1 + K1·r² + K2·r⁴): barrel distortion (K1 < 0) pulls the edges in, bending straight
// fences and walls. The ground homography and the height metrology assume a lens without
// it; Undistort first puts image points where such a lens would have shown them.
//
// A nil *Lens is no distortion: Undistort and Distort return the point unchanged.
type Lens struct {
	K1, K2 float64
	aspect float64
	rMono  float64 // undistorted radius up to which the model is monotonic (invertible)
}

// ErrLensFolds is returned for coefficients that fold the image within half its height
// of the centre (some image points would come from two directions): no lens does that.
var ErrLensFolds = errors.New("geom: these lens coefficients fold the image")

// NewLens checks the coefficients for an image of the given aspect (width/height). A
// polynomial strong enough for a wide lens eventually folds; the model holds out to Reach
// (the image's corners may lie beyond it: points there are pulled in to Reach).
func NewLens(k1, k2, aspect float64) (*Lens, error) {
	if aspect <= 0 {
		aspect = 1
	}
	l := &Lens{K1: k1, K2: k2, aspect: aspect}
	// The distorted radius grows up to rMono, then folds back: the smallest positive root of
	// its slope 1 + 3·K1·x + 5·K2·x² (x = r²), capped at 4.
	l.rMono = 4
	if x, ok := smallestPositiveRoot(5*k2, 3*k1, 1); ok && math.Sqrt(x) < l.rMono {
		l.rMono = math.Sqrt(x)
	}
	if l.Reach() < 0.5 {
		return nil, ErrLensFolds
	}
	return l, nil
}

// Reach is the distance from the image centre (in image heights, x scaled by the aspect)
// up to which the model is valid. The image's corners are at √(aspect²+1)/2.
func (l *Lens) Reach() float64 {
	if l == nil {
		return math.Inf(1)
	}
	return l.radius(l.rMono)
}

// Covers tells whether p (normalized) is within Reach.
func (l *Lens) Covers(p Point) bool {
	return l == nil || math.Hypot((p.X-0.5)*l.aspect, p.Y-0.5) <= l.Reach()
}

// smallestPositiveRoot of a·x² + b·x + c.
func smallestPositiveRoot(a, b, c float64) (float64, bool) {
	if math.Abs(a) < 1e-12 {
		if math.Abs(b) < 1e-12 {
			return 0, false
		}
		x := -c / b
		return x, x > 0
	}
	d := b*b - 4*a*c
	if d < 0 {
		return 0, false
	}
	x1, x2 := (-b-math.Sqrt(d))/(2*a), (-b+math.Sqrt(d))/(2*a)
	if x1 > x2 {
		x1, x2 = x2, x1
	}
	switch {
	case x1 > 0:
		return x1, true
	case x2 > 0:
		return x2, true
	}
	return 0, false
}

func (l *Lens) radius(r float64) float64 { r2 := r * r; return r * (1 + l.K1*r2 + l.K2*r2*r2) }
func (l *Lens) slope(r float64) float64  { r2 := r * r; return 1 + 3*l.K1*r2 + 5*l.K2*r2*r2 }

// Undistort maps an image point (normalized, 0–1) to where a lens without distortion would
// show it (normalized the same way; may fall outside 0–1).
func (l *Lens) Undistort(p Point) Point {
	if l == nil || (l.K1 == 0 && l.K2 == 0) {
		return p
	}
	x, y := (p.X-0.5)*l.aspect, p.Y-0.5
	rd := math.Hypot(x, y)
	if rd < 1e-12 {
		return p
	}
	lo, hi := 0.0, l.rMono // radius is increasing on [0, rMono]: bisection can't diverge
	if rd >= l.radius(hi) {
		lo = hi
	} else {
		for range 45 {
			mid := (lo + hi) / 2
			if l.radius(mid) < rd {
				lo = mid
			} else {
				hi = mid
			}
		}
	}
	s := (lo + hi) / 2 / rd
	return Point{X: x*s/l.aspect + 0.5, Y: y*s + 0.5}
}

// Distort is the inverse: where the lens shows a point of the undistorted image (for
// drawing ground grids and zones on the camera's own picture).
func (l *Lens) Distort(p Point) Point {
	if l == nil || (l.K1 == 0 && l.K2 == 0) {
		return p
	}
	x, y := (p.X-0.5)*l.aspect, p.Y-0.5
	r := math.Min(math.Hypot(x, y), l.rMono)
	if r < 1e-12 {
		return p
	}
	s := l.radius(r) / math.Hypot(x, y)
	return Point{X: x*s/l.aspect + 0.5, Y: y*s + 0.5}
}

// LensFit tells how straight the clicked lines are, before and after the correction: the
// rms distance of their points from a straight line, in image heights.
type LensFit struct {
	Before, After float64
	Lines         int
	Dropped       int // points left out: off their line's edge (a snap onto the wrong edge)
}

// FitLens finds the lens that makes lines straight that are straight in the world (fence
// tops, pool edges, wall tops, tile joints), each given as 3 or more image points
// (normalized). With 4 lines or more it fits K1 and K2, with fewer K1 only.
//
// Ground marks (image points and their ground positions, metres; 5 or more), when given,
// help: with the right lens they fit one homography; they also cover the image where no
// straight line was clicked.
func FitLens(lines [][]Point, aspect float64, img, gnd []Point) (*Lens, LensFit, error) {
	var fit LensFit
	var use [][]Point
	for _, ln := range lines {
		if len(ln) >= 3 {
			use = append(use, ln)
		}
	}
	if len(use) < 2 {
		return nil, fit, fmt.Errorf("geom: the lens needs 2 or more lines of 3 or more points (%d given)", len(use))
	}
	fit.Lines = len(use)
	l, err := fitLines(use, aspect, img, gnd)
	if err != nil {
		return nil, fit, err
	}
	// Points far off their straightened line (3 times the median, and over 1.5 px of a
	// 720 px picture) are a click or a snap off the edge: leave them out and fit again.
	var all []float64
	for _, ln := range use {
		all = append(all, lineResiduals(ln, l, aspect)...)
	}
	slices.Sort(all)
	limit := max(3*all[len(all)/2], 1.5/720)
	kept := make([][]Point, 0, len(use))
	for _, ln := range use {
		res := lineResiduals(ln, l, aspect)
		var k []Point
		for i, p := range ln {
			if res[i] <= limit {
				k = append(k, p)
			}
		}
		fit.Dropped += len(ln) - len(k)
		if len(k) >= 3 {
			kept = append(kept, k)
		}
	}
	if fit.Dropped > 0 && len(kept) >= 2 {
		if l2, err := fitLines(kept, aspect, img, gnd); err == nil {
			l, use = l2, kept
		}
	} else {
		fit.Dropped = 0
	}
	fit.Before, fit.After = straightness(use, nil, aspect), straightness(use, l, aspect)
	return l, fit, nil
}

// fitLines is one fit of the lens to lines of 3 or more points.
func fitLines(use [][]Point, aspect float64, img, gnd []Point) (*Lens, error) {
	// The model must hold for every clicked point.
	var reach float64
	for _, ln := range use {
		for _, p := range ln {
			reach = max(reach, math.Hypot((p.X-0.5)*aspect, p.Y-0.5))
		}
	}
	cost := func(k1, k2 float64) float64 {
		l, err := NewLens(k1, k2, aspect)
		if err != nil || l.Reach() < reach*1.02 {
			return math.Inf(1)
		}
		c := 0.0
		for _, ln := range use {
			c += lineError(ln, l, aspect)
		}
		if len(img) >= 5 && len(img) == len(gnd) {
			u := make([]Point, len(img))
			for i, p := range img {
				u[i] = l.Undistort(p)
			}
			if _, rms, err := FitHomography(u, gnd); err == nil {
				c += marksWeight * float64(len(use)) * rms * rms / span2(gnd)
			}
		}
		return c
	}
	// K1 alone first; K2 only when it makes the lines clearly straighter (fitting K2 to
	// reading errors bends the corners, where no line was clicked).
	bk1, bk2, best := search(cost, []float64{0}, [][2]float64{{1, 0}, {-1, 0}})
	if len(use) >= 4 {
		var k2s []float64
		for k2 := -0.4; k2 <= 0.6001; k2 += 0.05 {
			k2s = append(k2s, k2)
		}
		dirs := [][2]float64{{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {-1, -1}, {1, -1}, {-1, 1}}
		if k1, k2, c := search(cost, k2s, dirs); c < k2Gain*best {
			bk1, bk2 = k1, k2
		}
	}
	return NewLens(bk1, bk2, aspect)
}

// k2Gain: K2 is used when it brings the lines' squared error below this fraction of K1
// alone's.
const k2Gain = 0.85

// search minimizes cost over a grid (K1 × the given K2s), then by a local pattern search
// along dirs.
func search(cost func(k1, k2 float64) float64, k2s []float64, dirs [][2]float64) (float64, float64, float64) {
	bk1, bk2, best := 0.0, 0.0, cost(0, 0)
	for k1 := -1.2; k1 <= 0.5; k1 += 0.02 {
		for _, k2 := range k2s {
			if c := cost(k1, k2); c < best {
				bk1, bk2, best = k1, k2, c
			}
		}
	}
	for step := 0.01; step > 1e-5; {
		moved := false
		for _, d := range dirs {
			k1, k2 := bk1+d[0]*step, bk2+d[1]*step
			if c := cost(k1, k2); c < best {
				bk1, bk2, best, moved = k1, k2, c, true
			}
		}
		if !moved {
			step /= 2
		}
	}
	return bk1, bk2, best
}

// marksWeight weighs the ground marks' fit (squared residual over the marks' squared span)
// against the lines' straightness (squared residuals, image heights). 0: lines only (the
// marks didn't help in tests; kept for experiments).
const marksWeight = 0.0

// span2 is the squared size of the area the points cover.
func span2(pts []Point) float64 {
	minX, minY, maxX, maxY := math.Inf(1), math.Inf(1), math.Inf(-1), math.Inf(-1)
	for _, p := range pts {
		minX, minY, maxX, maxY = min(minX, p.X), min(minY, p.Y), max(maxX, p.X), max(maxY, p.Y)
	}
	return max((maxX-minX)*(maxX-minX)+(maxY-minY)*(maxY-minY), 1e-9)
}

// lineError is the sum of squared distances of a line's points from their best straight
// line after undistortion, each brought back to the camera's own pixels (divided by how
// much undistortion magnifies the image there). Measured in the undistorted image alone,
// a stronger correction would always look straighter: it stretches the edges, lines
// included.
func lineError(ln []Point, l *Lens, asp float64) float64 {
	u, mx, my, nx, ny := straightLine(ln, l, asp)
	var sum float64
	for i, p := range u {
		d := (p.X-mx)*nx + (p.Y-my)*ny
		sum += d * d / magnification(l, ln[i], p, asp)
	}
	return sum
}

// straightLine undistorts a line's points (centred, x scaled by the aspect) and fits a
// straight line to them: its centroid and unit normal.
func straightLine(ln []Point, l *Lens, asp float64) (u []Point, mx, my, nx, ny float64) {
	if asp <= 0 {
		asp = 1
	}
	u = make([]Point, len(ln))
	for i, p := range ln {
		q := l.Undistort(p)
		u[i] = Point{X: (q.X - 0.5) * asp, Y: q.Y - 0.5}
		mx += u[i].X
		my += u[i].Y
	}
	n := float64(len(u))
	mx, my = mx/n, my/n
	var sxx, sxy, syy float64
	for _, p := range u {
		dx, dy := p.X-mx, p.Y-my
		sxx += dx * dx
		sxy += dx * dy
		syy += dy * dy
	}
	theta := 0.5 * math.Atan2(2*sxy, sxx-syy) // the line's direction
	return u, mx, my, -math.Sin(theta), math.Cos(theta)
}

// lineResiduals is each point's distance from its line's best straight line, after
// undistortion, in the camera's image heights (as lineError).
func lineResiduals(ln []Point, l *Lens, asp float64) []float64 {
	u, mx, my, nx, ny := straightLine(ln, l, asp)
	out := make([]float64, len(ln))
	for i, p := range u {
		d := (p.X-mx)*nx + (p.Y-my)*ny
		out[i] = math.Abs(d) / math.Sqrt(magnification(l, ln[i], p, asp))
	}
	return out
}

// magnification is how much undistortion scales distances at a point (geometric mean of
// the radial and the tangential scale), squared.
func magnification(l *Lens, p, u Point, asp float64) float64 {
	if l == nil || (l.K1 == 0 && l.K2 == 0) {
		return 1
	}
	rd := math.Hypot((p.X-0.5)*asp, p.Y-0.5)
	ru := math.Hypot(u.X, u.Y)
	if rd < 1e-9 {
		return 1
	}
	tang := ru / rd
	rad := 1 / l.slope(ru)
	return tang * rad
}

// straightness is the rms distance of the lines' points from their best straight lines,
// in the camera's image heights.
func straightness(lines [][]Point, l *Lens, aspect float64) float64 {
	var sum float64
	var n int
	for _, ln := range lines {
		sum += lineError(ln, l, aspect)
		n += len(ln)
	}
	return math.Sqrt(sum / float64(n))
}
