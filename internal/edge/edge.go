// Package edge finds edges in a picture: given a few clicks along an edge (a fence top,
// a pool's edge), the points of the edge itself, to sub-pixel precision. calibrate's page
// uses it for the lens's straight lines: clicking 15 points exactly on an edge is tedious;
// 3 to 5 rough clicks and Snap do better.
package edge

import (
	"image"
	"image/draw"
	"math"
	"slices"

	"github.com/eduardpaul/goculus/internal/geom"
)

// Gray is a picture's brightness, for edge searches.
type Gray struct {
	w, h int
	v    []float64
}

// NewGray converts a picture.
func NewGray(img image.Image) *Gray {
	b := img.Bounds()
	rgba, ok := img.(*image.RGBA)
	if !ok || b.Min != (image.Point{}) {
		rgba = image.NewRGBA(image.Rect(0, 0, b.Dx(), b.Dy()))
		draw.Draw(rgba, rgba.Bounds(), img, b.Min, draw.Src)
	}
	g := &Gray{w: b.Dx(), h: b.Dy(), v: make([]float64, b.Dx()*b.Dy())}
	for y := range g.h {
		for x := range g.w {
			o := rgba.PixOffset(x, y)
			g.v[y*g.w+x] = 0.299*float64(rgba.Pix[o]) + 0.587*float64(rgba.Pix[o+1]) + 0.114*float64(rgba.Pix[o+2])
		}
	}
	return g
}

// at is the brightness at (x, y) in pixels, bilinear; NaN outside.
func (g *Gray) at(x, y float64) float64 {
	x0, y0 := math.Floor(x), math.Floor(y)
	if x0 < 0 || y0 < 0 || int(x0) >= g.w-1 || int(y0) >= g.h-1 {
		return math.NaN()
	}
	fx, fy := x-x0, y-y0
	i := int(y0)*g.w + int(x0)
	return g.v[i]*(1-fx)*(1-fy) + g.v[i+1]*fx*(1-fy) + g.v[i+g.w]*(1-fx)*fy + g.v[i+g.w+1]*fx*fy
}

// Snapping's knobs, in pixels.
const (
	step   = 8   // between the points returned
	search = 5   // how far from the clicked curve the edge may be
	keep   = 1.5 // how far a point may stray from its neighbours' line (continuity)
)

type sample struct{ x, y, nx, ny float64 } // a point of the guide curve and its normal

// Snap returns points on the edge that the clicks (normalized image points, 2 or more,
// in order along the edge) follow, about every 8 px. The clicks guide a smooth curve
// (through every click); across it, within 5 px, the strongest brightness step of the
// edge's polarity is the edge, kept only where it continues its neighbours (a tile joint
// or a parallel kerb nearby doesn't capture the line), refined to sub-pixel. Where no
// edge is found (hidden, faded) there's no point. Bend the guide closer with more clicks.
func Snap(g *Gray, clicks []geom.Point) []geom.Point {
	if len(clicks) < 2 {
		return nil
	}
	px := make([][2]float64, len(clicks))
	for i, c := range clicks {
		px[i] = [2]float64{c.X * float64(g.w), c.Y * float64(g.h)}
	}
	guide := spline(px)
	if len(guide) < 5 {
		return nil
	}
	// The edge's polarity (dark to light or back along the normal): the most common.
	hits := make([]hit, len(guide))
	var pos int
	for i, s := range guide {
		hits[i] = g.find(s, -search, search, 0)
		if hits[i].g > 0 {
			pos++
		}
	}
	sign := -1.0
	if 2*pos >= len(guide) {
		sign = 1
	}
	for i, s := range guide {
		hits[i] = g.find(s, -search, search, sign)
	}
	// Continuity: the moving median of the neighbours' offsets.
	var out []geom.Point
	for i, s := range guide {
		var w []float64
		for j := max(0, i-4); j <= min(len(hits)-1, i+4); j++ {
			if !math.IsNaN(hits[j].t) {
				w = append(w, hits[j].t)
			}
		}
		if len(w) == 0 {
			continue
		}
		slices.Sort(w)
		c := w[len(w)/2]
		h := g.find(s, c-keep, c+keep, sign)
		if math.IsNaN(h.t) || h.t <= c-keep || h.t >= c+keep {
			continue
		}
		t := h.t + g.subpixel(s, h.t, sign)
		out = append(out, geom.Point{X: (s.x + t*s.nx) / float64(g.w), Y: (s.y + t*s.ny) / float64(g.h)})
	}
	return out
}

type hit struct{ t, g float64 }

// grad is the brightness step across the guide at offset t.
func (g *Gray) grad(s sample, t float64) float64 {
	return g.at(s.x+(t+0.5)*s.nx, s.y+(t+0.5)*s.ny) - g.at(s.x+(t-0.5)*s.nx, s.y+(t-0.5)*s.ny)
}

// find is the strongest step of the given sign (0: either) between offsets lo and hi.
func (g *Gray) find(s sample, lo, hi, sign float64) hit {
	best := hit{math.NaN(), 0}
	for t := lo; t <= hi+1e-9; t += 0.25 {
		gv := g.grad(s, t)
		if math.IsNaN(gv) || (sign != 0 && gv*sign <= 0) {
			continue
		}
		if math.IsNaN(best.t) || math.Abs(gv) > math.Abs(best.g) {
			best = hit{t, gv}
		}
	}
	return best
}

// subpixel is the offset of the step's peak from t (a parabola through its neighbours).
func (g *Gray) subpixel(s sample, t, sign float64) float64 {
	gm, g0, gp := sign*g.grad(s, t-0.25), sign*g.grad(s, t), sign*g.grad(s, t+0.25)
	den := gm - 2*g0 + gp
	if !(den < 0) {
		return 0
	}
	return math.Max(-0.25, math.Min(0.25, 0.25*0.5*(gm-gp)/den))
}

// spline samples a Catmull-Rom curve through the points about every step px, with the
// normals.
func spline(p [][2]float64) []sample {
	cp := append([][2]float64{p[0]}, p...)
	cp = append(cp, p[len(p)-1])
	var out []sample
	for seg := 1; seg < len(cp)-2; seg++ {
		p0, p1, p2, p3 := cp[seg-1], cp[seg], cp[seg+1], cp[seg+2]
		n := max(2, int(math.Hypot(p2[0]-p1[0], p2[1]-p1[1])/step))
		last := n
		if seg < len(cp)-3 {
			last = n - 1 // the next segment starts at p2
		}
		for i := 0; i <= last; i++ {
			u := float64(i) / float64(n)
			at := func(k int) float64 {
				return 0.5 * (2*p1[k] + (-p0[k]+p2[k])*u + (2*p0[k]-5*p1[k]+4*p2[k]-p3[k])*u*u + (-p0[k]+3*p1[k]-3*p2[k]+p3[k])*u*u*u)
			}
			dt := func(k int) float64 {
				return 0.5 * ((-p0[k] + p2[k]) + 2*(2*p0[k]-5*p1[k]+4*p2[k]-p3[k])*u + 3*(-p0[k]+3*p1[k]-3*p2[k]+p3[k])*u*u)
			}
			tx, ty := dt(0), dt(1)
			l := math.Hypot(tx, ty)
			if l == 0 {
				continue
			}
			out = append(out, sample{at(0), at(1), -ty / l, tx / l})
		}
	}
	return out
}
