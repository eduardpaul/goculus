package overlay

import (
	"image"
	"image/color"
	"testing"

	"github.com/eduardpaul/goculus/internal/geom"
)

func TestDraw(t *testing.T) {
	t.Parallel()
	c := New(image.NewRGBA(image.Rect(0, 0, 200, 100)))
	c.Line(geom.Point{X: 0, Y: 0.5}, geom.Point{X: 1, Y: 0.5}, Red, 1, 1)
	if got := c.RGBAAt(100, 50); got != Red {
		t.Fatalf("line pixel %v", got)
	}
	c.Dot(geom.Point{X: 0.25, Y: 0.25}, Green, 3)
	if got := c.RGBAAt(50, 25); got != Green {
		t.Fatalf("dot pixel %v", got)
	}
	c.Text(geom.Point{X: 0.9, Y: 0.9}, "label", White) // clamped inside, no panic
	c.Cross(geom.Point{X: 2, Y: 2}, Yellow, 5)         // off-image: ignored
	c.Line(geom.Point{X: -1e6, Y: 0}, geom.Point{X: 1e6, Y: 1}, Cyan, 1, 1)
	if c.RGBAAt(0, 99) == (color.RGBA{}) {
		t.Log("far line skipped, as intended")
	}
}
