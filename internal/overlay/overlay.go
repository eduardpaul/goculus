// Package overlay draws lines, circles and labels on camera frames, in normalized image
// coordinates (0–1): calibration grids, zones, points, boxes.
package overlay

import (
	"image"
	"image/color"
	"image/draw"
	"math"

	"golang.org/x/image/font"
	"golang.org/x/image/font/basicfont"
	"golang.org/x/image/math/fixed"

	"github.com/eduardpaul/goculus/internal/geom"
)

// Canvas is a frame to draw on.
type Canvas struct {
	*image.RGBA
	w, h float64
}

// New copies img into a drawable canvas.
func New(img image.Image) *Canvas {
	b := img.Bounds()
	c := &Canvas{RGBA: image.NewRGBA(image.Rect(0, 0, b.Dx(), b.Dy())), w: float64(b.Dx()), h: float64(b.Dy())}
	draw.Draw(c.RGBA, c.Bounds(), img, b.Min, draw.Src)
	return c
}

// Some colours.
var (
	White   = color.RGBA{255, 255, 255, 255}
	Yellow  = color.RGBA{255, 220, 0, 255}
	Red     = color.RGBA{255, 40, 40, 255}
	Cyan    = color.RGBA{0, 220, 255, 255}
	Magenta = color.RGBA{255, 60, 220, 255}
	Green   = color.RGBA{60, 255, 60, 255}
	Orange  = color.RGBA{255, 150, 30, 255}
)

func (c *Canvas) px(p geom.Point) (float64, float64) { return p.X * c.w, p.Y * c.h }

// blend paints one pixel with alpha a (0–1).
func (c *Canvas) blend(x, y int, col color.RGBA, a float64) {
	if x < 0 || y < 0 || x >= c.Rect.Dx() || y >= c.Rect.Dy() {
		return
	}
	i := c.PixOffset(x, y)
	for k, v := range [3]uint8{col.R, col.G, col.B} {
		c.Pix[i+k] = uint8(float64(c.Pix[i+k])*(1-a) + float64(v)*a)
	}
	c.Pix[i+3] = 255
}

// Line draws from a to b, width pixels wide, with opacity alpha.
func (c *Canvas) Line(a, b geom.Point, col color.RGBA, width int, alpha float64) {
	x0, y0 := c.px(a)
	x1, y1 := c.px(b)
	n := int(math.Max(math.Abs(x1-x0), math.Abs(y1-y0))) + 1
	if n > 20000 { // far off-image ends (near the horizon): not worth drawing
		return
	}
	r := width / 2
	for i := 0; i <= n; i++ {
		t := float64(i) / float64(n)
		x, y := int(x0+(x1-x0)*t), int(y0+(y1-y0)*t)
		for dx := -r; dx <= r; dx++ {
			for dy := -r; dy <= r; dy++ {
				c.blend(x+dx, y+dy, col, alpha)
			}
		}
	}
}

// Polyline draws connected segments; closed joins the last point to the first.
func (c *Canvas) Polyline(pts []geom.Point, col color.RGBA, width int, closed bool) {
	for i := 1; i < len(pts); i++ {
		c.Line(pts[i-1], pts[i], col, width, 1)
	}
	if closed && len(pts) > 2 {
		c.Line(pts[len(pts)-1], pts[0], col, width, 1)
	}
}

// Dot draws a filled disc of radius r pixels.
func (c *Canvas) Dot(p geom.Point, col color.RGBA, r int) {
	x, y := c.px(p)
	for dx := -r; dx <= r; dx++ {
		for dy := -r; dy <= r; dy++ {
			if dx*dx+dy*dy <= r*r {
				c.blend(int(x)+dx, int(y)+dy, col, 1)
			}
		}
	}
}

// Cross draws an × of half-size r pixels.
func (c *Canvas) Cross(p geom.Point, col color.RGBA, r int) {
	x, y := c.px(p)
	for d := -r; d <= r; d++ {
		for t := -1; t <= 1; t++ {
			c.blend(int(x)+d, int(y)+d+t, col, 1)
			c.blend(int(x)+d, int(y)-d+t, col, 1)
		}
	}
}

// Text writes s with its top-left corner at p, on a dark box so it reads on any image.
func (c *Canvas) Text(p geom.Point, s string, col color.RGBA) {
	x, y := c.px(p)
	face := basicfont.Face7x13
	w := font.MeasureString(face, s).Ceil()
	x = math.Min(math.Max(x, 0), c.w-float64(w)-4)
	y = math.Min(math.Max(y, 0), c.h-17)
	for dx := 0; dx < w+4; dx++ {
		for dy := 0; dy < 17; dy++ {
			c.blend(int(x)+dx, int(y)+dy, color.RGBA{0, 0, 0, 255}, 0.6)
		}
	}
	d := font.Drawer{Dst: c.RGBA, Src: image.NewUniform(col), Face: face,
		Dot: fixed.P(int(x)+2, int(y)+13)}
	d.DrawString(s)
}
