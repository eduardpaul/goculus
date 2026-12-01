package main

import (
	"strings"
	"testing"

	"github.com/eduardpaul/goculus/internal/config"
)

// The YAML the page gives back parses into the same calibration.
func TestCalibrationYAMLRoundTrip(t *testing.T) {
	t.Parallel()
	c := calibration{
		Ground: []groundJSON{{Image: [2]float64{0.08, 0.95}, Ground: [2]float64{0, 0}}, {Image: [2]float64{0.93, 0.96}, Ground: [2]float64{6, 0}},
			{Image: [2]float64{0.78, 0.42}, Ground: [2]float64{6, 9}}, {Image: [2]float64{0.21, 0.43}, Ground: [2]float64{0, 9}},
			{Image: [2]float64{0.4923, 0.6378}, Ground: [2]float64{3, 4.5}}},
		Verticals: []verticalJSON{{Bottom: [2]float64{0.21, 0.43}, Top: [2]float64{0.20, 0.28}, Height: 2.5},
			{Bottom: [2]float64{0.78, 0.42}, Top: [2]float64{0.79, 0.28}, Height: 2.3}},
		Lines: [][][2]float64{{{0.1, 0.9}, {0.2, 0.7}, {0.3, 0.5}}, {{0.9, 0.9}, {0.8, 0.7}, {0.7, 0.5}}},
	}
	y := "cameras:\n  backyard:\n" + c.yaml()
	f, err := config.Parse([]byte(y))
	if err != nil {
		t.Fatalf("%v\n%s", err, y)
	}
	got := fromConfig(f.Cameras["backyard"])
	if len(got.Ground) != 5 || got.Ground[4] != c.Ground[4] || len(got.Verticals) != 2 || got.Verticals[0] != c.Verticals[0] ||
		len(got.Lines) != 2 || got.Lines[1][2] != c.Lines[1][2] {
		t.Fatalf("round trip: %+v\n%s", got, y)
	}
	if !strings.Contains(y, "height: 2.5m") {
		t.Fatalf("heights with units: %s", y)
	}
	// apply replaces the calibration and keeps the rest.
	cam := config.Camera{Detect: "backyard", Ground: []config.GroundRef{{}}}
	if a := c.apply(cam); a.Detect != "backyard" || len(a.Ground) != 5 || len(a.Lens.Lines) != 2 {
		t.Fatalf("apply: %+v", a)
	}
}
