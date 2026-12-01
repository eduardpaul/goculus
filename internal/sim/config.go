package sim

import (
	"math/rand/v2"
)

// Config is the goculus camera section an installer would write for this scene: the
// calibration marks as measured (with tape and image-reading errors from Marks), the
// zones and the points.
func (s *Scene) Config(rng *rand.Rand, cam string) map[string]any {
	c := &s.Camera
	n := func(sd float64) float64 { return rng.NormFloat64() * sd }
	round := func(v float64, digits float64) float64 {
		p := 1.0
		for range int(digits) {
			p *= 10
		}
		return float64(int64(v*p+0.5)) / p
	}
	img := func(v Vec3) []float64 {
		x, y, _, _ := c.Project(v)
		return []float64{round(x+n(s.Marks.Click), 4), round(y+n(s.Marks.Click), 4)}
	}
	var ground []map[string]any
	for _, g := range s.Marks.Ground {
		if x, y, _, ok := c.Project(Vec3{g[0], g[1], 0}); !ok || x < 0 || x > 1 || y < 0 || y > 1 {
			continue // not in view
		}
		ground = append(ground, map[string]any{
			"image":  img(Vec3{g[0], g[1], 0}),
			"ground": []float64{round(g[0]+n(s.Marks.Noise), 2), round(g[1]+n(s.Marks.Noise), 2)},
		})
	}
	var verticals []map[string]any
	for _, v := range s.Marks.Verticals {
		verticals = append(verticals, map[string]any{
			"bottom": img(Vec3{v.At[0], v.At[1], 0}),
			"top":    img(Vec3{v.At[0], v.At[1], v.Height}),
			"height": round(v.Height+n(s.Marks.Noise), 2),
		})
	}
	zones := map[string]any{}
	for name, z := range s.Zones {
		zc := map[string]any{"ground": z.Ground}
		if z.Labels != nil {
			zc["labels"] = z.Labels
		}
		if z.Guard != nil {
			zc["guard"] = z.Guard
		}
		zones[name] = zc
	}
	points := map[string]any{}
	for name, p := range s.Points {
		points[name] = map[string]any{"ground": p.Ground, "radius": p.Radius}
	}
	camCfg := map[string]any{
		"detect":    cam,
		"labels":    []string{"person"},
		"ground":    ground,
		"verticals": verticals,
	}
	if len(zones) > 0 {
		camCfg["zones"] = zones
	}
	if len(points) > 0 {
		camCfg["points"] = points
	}
	return map[string]any{"cameras": map[string]any{cam: camCfg}}
}
