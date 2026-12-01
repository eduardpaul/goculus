package sim

import (
	"cmp"
	"image"
	"image/color"
	"math"
	"slices"
)

// Background renders the static scene (ground, walls, posts, sky) by casting a ray
// through every pixel.
func (s *Scene) Background() *image.RGBA {
	c := &s.Camera
	img := image.NewRGBA(image.Rect(0, 0, c.Width, c.Height))
	sun := Vec3{-0.4, -0.6, 0.7}.Norm()
	for py := range c.Height {
		for px := range c.Width {
			col := s.shade(c.Ray(float64(px)+0.5, float64(py)+0.5), sun)
			img.SetRGBA(px, py, col)
		}
	}
	return img
}

// shade is the colour seen along dir from the camera.
func (s *Scene) shade(dir Vec3, sun Vec3) color.RGBA {
	o := s.Camera.Pos
	best := math.Inf(1)
	col := rgba(s.Sky)
	if dir.Z < 0 {
		if t := -o.Z / dir.Z; t < best {
			best = t
			p := o.Add(dir.Mul(t))
			col = s.groundColor(p.X, p.Y)
		}
	}
	for _, w := range s.Walls {
		a := Vec3{w.From[0], w.From[1], 0}
		ab := Vec3{w.To[0] - w.From[0], w.To[1] - w.From[1], 0}
		n := Vec3{-ab.Y, ab.X, 0}.Norm()
		den := dir.Dot(n)
		if math.Abs(den) < 1e-9 {
			continue
		}
		t := a.Sub(o).Dot(n) / den
		if t <= 0 || t >= best {
			continue
		}
		p := o.Add(dir.Mul(t))
		sAlong := p.Sub(a).Dot(ab.Norm())
		if sAlong < 0 || sAlong > ab.Len() || p.Z < w.Bottom || p.Z > w.Top {
			continue
		}
		best = t
		col = wallColor(w, sAlong, p.Z, 0.72+0.28*math.Abs(n.Dot(sun)))
	}
	for _, pt := range s.Posts {
		// |(o + t·dir)xy − c|² = r²
		dx, dy := o.X-pt.At[0], o.Y-pt.At[1]
		qa := dir.X*dir.X + dir.Y*dir.Y
		qb := 2 * (dx*dir.X + dy*dir.Y)
		qc := dx*dx + dy*dy - pt.Radius*pt.Radius
		disc := qb*qb - 4*qa*qc
		if qa < 1e-12 || disc < 0 {
			continue
		}
		t := (-qb - math.Sqrt(disc)) / (2 * qa)
		if t <= 0 || t >= best {
			continue
		}
		p := o.Add(dir.Mul(t))
		if p.Z < 0 || p.Z > pt.Height {
			continue
		}
		best = t
		n := Vec3{p.X - pt.At[0], p.Y - pt.At[1], 0}.Norm()
		col = scale(rgba(pt.Color), 0.6+0.4*math.Max(0, n.Dot(sun)))
	}
	return col
}

func (s *Scene) groundColor(x, y float64) color.RGBA {
	col := rgba(s.Ground)
	for i := len(s.Regions) - 1; i >= 0; i-- {
		r := s.Regions[i]
		if !inPolygon(r.Polygon, x, y) {
			continue
		}
		col = rgba(r.Color)
		if r.Grain > 0 {
			col = scale(col, 1+r.Grain*(hash(math.Floor(x*25), math.Floor(y*25))-0.5))
		}
		if r.Tile > 0 {
			const grout = 0.012
			fx := x/r.Tile - math.Floor(x/r.Tile)
			fy := y/r.Tile - math.Floor(y/r.Tile)
			if fx*r.Tile < grout || fy*r.Tile < grout {
				col = rgba(r.Grout)
			}
		}
		break
	}
	return col
}

func wallColor(w Wall, sAlong, z, light float64) color.RGBA {
	for _, op := range w.Openings {
		if sAlong >= op.S0 && sAlong <= op.S1 && z >= op.Z0 && z <= op.Z1 {
			return scale(rgba(op.Color), light)
		}
	}
	col := rgba(w.Color)
	if w.Block[0] > 0 && w.Block[1] > 0 {
		row := math.Floor(z / w.Block[1])
		off := 0.0
		if int(row)%2 == 1 {
			off = w.Block[0] / 2
		}
		fs := (sAlong + off) / w.Block[0]
		fz := z / w.Block[1]
		const mortar = 0.012
		if (fs-math.Floor(fs))*w.Block[0] < mortar || (fz-math.Floor(fz))*w.Block[1] < mortar {
			col = scale(col, 0.82)
		}
	}
	return scale(col, light)
}

// Frame renders frame i: the background with the people present, farthest first.
func (s *Scene) Frame(bg *image.RGBA, i int) *image.RGBA {
	img := image.NewRGBA(bg.Rect)
	copy(img.Pix, bg.Pix)
	type drawn struct {
		p     *Person
		sk    Skeleton
		depth float64
	}
	var ds []drawn
	for k := range s.People {
		p := &s.People[k]
		st, ok := p.At(s.Time(i))
		if !ok {
			continue
		}
		sk := p.Skeleton(st)
		_, _, depth, ok := s.Camera.Project(sk.Head)
		if ok {
			ds = append(ds, drawn{p, sk, depth})
		}
	}
	slices.SortFunc(ds, func(a, b drawn) int { return cmp.Compare(b.depth, a.depth) })
	for _, d := range ds {
		s.drawPerson(img, d.p, d.sk)
	}
	return img
}

func (s *Scene) drawPerson(img *image.RGBA, p *Person, sk Skeleton) {
	c := &s.Camera
	px := func(v Vec3) (float64, float64, float64, bool) {
		x, y, depth, ok := c.Project(v)
		return x * float64(c.Width), y * float64(c.Height), depth, ok
	}
	limb := func(a, b Vec3, r float64, col RGB) {
		ax, ay, ad, ok1 := px(a)
		bx, by, bd, ok2 := px(b)
		if !ok1 || !ok2 {
			return
		}
		rp := c.PixelsPerMetre((ad+bd)/2) * r
		capsule(img, ax, ay, bx, by, rp, rgba(col))
	}
	k := sk.KP
	r := sk.R
	limb(k[11], k[13], r*1.2, p.Pants)
	limb(k[13], k[15], r, p.Pants)
	limb(k[12], k[14], r*1.2, p.Pants)
	limb(k[14], k[16], r, p.Pants)
	// torso: a quad between shoulders and hips
	var quad [][2]float64
	for _, v := range []Vec3{k[5], k[6], k[12], k[11]} {
		x, y, _, ok := px(v)
		if !ok {
			return
		}
		quad = append(quad, [2]float64{x, y})
	}
	fillPolygon(img, quad, rgba(p.Shirt))
	limb(k[5], k[6], r*1.3, p.Shirt)
	limb(k[11], k[12], r*1.3, p.Pants)
	limb(k[5], k[7], r, p.Shirt)
	limb(k[7], k[9], r*0.85, p.Skin)
	limb(k[6], k[8], r, p.Shirt)
	limb(k[8], k[10], r*0.85, p.Skin)
	neckTop := mid(k[3], k[4])
	limb(mid(k[5], k[6]), neckTop, r, p.Skin)
	if hx, hy, hd, ok := px(sk.Head); ok {
		disc(img, hx, hy, c.PixelsPerMetre(hd)*sk.HeadR*1.1, rgba(p.Skin))
		// hair on the back half, so the facing shows
		bx, by, _, ok2 := px(sk.Head.Add(sk.Head.Sub(k[0]).Mul(0.35)))
		if ok2 {
			disc(img, bx, by, c.PixelsPerMetre(hd)*sk.HeadR*0.95, color.RGBA{60, 40, 30, 255})
		}
	}
}

func capsule(img *image.RGBA, ax, ay, bx, by, r float64, col color.RGBA) {
	r = math.Max(r, 0.8)
	x0, x1 := int(math.Min(ax, bx)-r-1), int(math.Max(ax, bx)+r+1)
	y0, y1 := int(math.Min(ay, by)-r-1), int(math.Max(ay, by)+r+1)
	dx, dy := bx-ax, by-ay
	l2 := dx*dx + dy*dy
	for y := y0; y <= y1; y++ {
		for x := x0; x <= x1; x++ {
			if !(image.Point{x, y}.In(img.Rect)) {
				continue
			}
			t := 0.0
			if l2 > 0 {
				t = math.Max(0, math.Min(1, ((float64(x)+0.5-ax)*dx+(float64(y)+0.5-ay)*dy)/l2))
			}
			ex, ey := float64(x)+0.5-(ax+t*dx), float64(y)+0.5-(ay+t*dy)
			if ex*ex+ey*ey <= r*r {
				img.SetRGBA(x, y, col)
			}
		}
	}
}

func disc(img *image.RGBA, cx, cy, r float64, col color.RGBA) { capsule(img, cx, cy, cx, cy, r, col) }

func fillPolygon(img *image.RGBA, pts [][2]float64, col color.RGBA) {
	x0, y0, x1, y1 := math.Inf(1), math.Inf(1), math.Inf(-1), math.Inf(-1)
	poly := make([]P2, len(pts))
	for i, p := range pts {
		x0, x1, y0, y1 = math.Min(x0, p[0]), math.Max(x1, p[0]), math.Min(y0, p[1]), math.Max(y1, p[1])
		poly[i] = P2{p[0], p[1]}
	}
	for y := int(y0); y <= int(y1); y++ {
		for x := int(x0); x <= int(x1); x++ {
			if image.Pt(x, y).In(img.Rect) && inPolygon(poly, float64(x)+0.5, float64(y)+0.5) {
				img.SetRGBA(x, y, col)
			}
		}
	}
}

func inPolygon(pg []P2, x, y float64) bool {
	in := false
	for i, j := 0, len(pg)-1; i < len(pg); j, i = i, i+1 {
		a, b := pg[i], pg[j]
		if (a[1] > y) != (b[1] > y) && x < (b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0] {
			in = !in
		}
	}
	return in
}

func rgba(c RGB) color.RGBA { return color.RGBA{c[0], c[1], c[2], 255} }

func scale(c color.RGBA, k float64) color.RGBA {
	f := func(v uint8) uint8 { return uint8(math.Max(0, math.Min(255, float64(v)*k))) }
	return color.RGBA{f(c.R), f(c.G), f(c.B), 255}
}

// hash is a deterministic pseudo-random value in [0, 1) for a grid cell.
func hash(x, y float64) float64 {
	h := uint64(int64(x)*73856093) ^ uint64(int64(y)*19349663)
	h ^= h >> 13
	h *= 0x5bd1e995
	h ^= h >> 15
	return float64(h%10000) / 10000
}
