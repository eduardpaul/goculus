package track

import (
	"fmt"
	"testing"

	"github.com/eduardpaul/goculus/internal/detect"
)

// passingInFront replays the street sequence seen live (doorbell camera, 12:01:56): a car
// parked across the street (foot y 0.650, box 0.18×0.15); a car driving past in front of
// it (closer: bigger, lower) from the right to the left. While the passing car covers the
// parked one's lower part, the detector still sees the parked car, but only its top:
// the box keeps its top edge while its bottom is cut off. When the passing car covers it
// completely, the parked car isn't detected. Then it is seen whole again.
//
// It returns the parked car's track after the sequence, and its lowest foot y while it
// was tracked.
func passingInFront(t *testing.T, cfg Config) (Track, float32) {
	t.Helper()
	r := &run{t: t, tr: New(cfg), started: map[int]string{}, ended: map[int]bool{}}
	const px, top, w, h = 0.755, 0.50, 0.18, 0.15 // parked: centre x, top, size
	parked := func(visibleH float32) detect.Det {
		return detect.Det{Class: detect.ClassID("car"), Label: "car", Score: 0.88,
			X1: px - w/2, Y1: top, X2: px + w/2, Y2: top + visibleH}
	}
	f := 0
	for ; f < 50; f++ {
		r.step(f, parked(h))
	}
	minFoot := float32(1)
	for x := float32(1.0); x > 0.3; x -= 0.06 { // the passing car, 0.06 per frame
		passing := box("car", 0.92, x, 0.615, 0.26, 0.24) // foot y 0.735
		dx := x - px
		if dx < 0 {
			dx = -dx
		}
		var res Result
		switch {
		case dx < 0.06: // fully covered
			res = r.step(f, passing)
		case dx < 0.22: // lower part covered: the visible box shrinks from the bottom
			res = r.step(f, passing, parked(h*(0.4+0.6*(dx-0.06)/0.16)))
		default:
			res = r.step(f, passing, parked(h))
		}
		for _, tk := range res.Tracks {
			if tk.ID == 1 && tk.State == StateTracked {
				_, fy := tk.Box.Foot()
				minFoot = min(minFoot, fy)
			}
		}
		f++
	}
	var res Result
	for end := f + 25; f < end; f++ { // 5 s parked again, alone
		res = r.step(f, parked(h))
	}
	for _, tk := range res.Tracks {
		if tk.State == StateTracked {
			return tk, minFoot
		}
	}
	t.Fatal("no tracked car at the end")
	return Track{}, 0
}

func TestOccludedFromBelowKeepsTrack(t *testing.T) {
	for _, occl := range []bool{false, true} {
		t.Run(fmt.Sprintf("occlusion aware %v", occl), func(t *testing.T) {
			t.Parallel()
			cfg := DefaultConfig(fps)
			cfg.Aspect = 16.0 / 9
			cfg.Occlusion = occl
			got, minFoot := passingInFront(t, cfg)
			_, fy := got.Box.Foot()
			t.Logf("parked car after: #%d foot y %.3f; highest foot while covered: %.3f", got.ID, fy, minFoot)
			if !occl {
				return // the reference behaviour, logged for comparison
			}
			if got.ID != 1 {
				t.Errorf("parked car got a new ID: #%d", got.ID)
			}
			if minFoot < 0.64 {
				t.Errorf("foot point rose to %.3f while the car was covered from below (true 0.650)", minFoot)
			}
		})
	}
}

// A person walking behind a parked car: the car hides their legs, so the detection's
// bottom is the car's top edge. The track keeps moving sideways, keeps its foot where the
// person stands (y 0.70), and says the foot is estimated (Occluded). A person standing in
// front of the car is not occluded.
func TestWalkingBehindCar(t *testing.T) {
	t.Parallel()
	cfg := DefaultConfig(fps)
	r := &run{t: t, tr: New(cfg), started: map[int]string{}, ended: map[int]bool{}}
	car := box("car", 0.9, 0.50, 0.70, 0.30, 0.16) // y 0.62–0.78
	person := func(x, bottom float32) detect.Det {
		return detect.Det{Class: 0, Label: "person", Score: 0.85, X1: x - 0.04, Y1: 0.40, X2: x + 0.04, Y2: bottom}
	}
	var res Result
	for f := range 40 {
		x := 0.10 + 0.02*float32(f)
		bottom := float32(0.70) // feet visible, standing at y 0.70
		if x > 0.33 && x < 0.67 {
			bottom = 0.62 // legs behind the car: the box ends at the car's top
		}
		res = r.step(f, car, person(x, bottom))
		if x > 0.40 && x < 0.60 {
			for _, tk := range res.Tracks {
				if tk.Label != "person" {
					continue
				}
				if _, fy := tk.Box.Foot(); fy < 0.68 || !tk.Occluded {
					t.Fatalf("x %.2f: person foot y %.3f occluded %v; want ≈ 0.70, occluded", x, fy, tk.Occluded)
				}
			}
		}
	}
	people := 0
	for _, label := range r.started {
		if label == "person" {
			people++
		}
	}
	if people != 1 {
		t.Fatalf("%d person tracks, want 1", people)
	}
	for _, tk := range res.Tracks {
		if tk.Label == "person" {
			if fx, _ := tk.Box.Foot(); fx < 0.85 || tk.Occluded {
				t.Fatalf("after the car: %+v", tk)
			}
		}
	}

	// In front of the car (lower in the image): not covered.
	r2 := &run{t: t, tr: New(cfg), started: map[int]string{}, ended: map[int]bool{}}
	for f := range 5 {
		res = r2.step(f, car, detect.Det{Class: 0, Label: "person", Score: 0.85, X1: 0.46, Y1: 0.50, X2: 0.54, Y2: 0.90})
	}
	for _, tk := range res.Tracks {
		if tk.Occluded {
			t.Fatalf("%s in front marked occluded", tk.Label)
		}
	}
}

// A track whose remembered size is wrong (here: it once matched a bigger box) while a big
// foreground box always overlaps its bottom must not stay anchored on that size: after
// MaxOccluded the detections are taken as they are.
func TestAnchoringEnds(t *testing.T) {
	t.Parallel()
	cfg := DefaultConfig(fps)
	r := &run{t: t, tr: New(cfg), started: map[int]string{}, ended: map[int]bool{}}
	foreground := box("car", 0.96, 0.53, 0.77, 0.57, 0.44) // y 0.55–0.99, always there
	bigger := box("car", 0.9, 0.38, 0.59, 0.13, 0.17)      // one frame: foot 0.675
	normal := box("car", 0.9, 0.38, 0.57, 0.13, 0.13)      // its real box: foot 0.635
	r.step(0, foreground, bigger)
	r.step(1, foreground, bigger)
	var res Result
	for f := 2; f < 40; f++ { // 7.6 s
		res = r.step(f, foreground, normal)
	}
	for _, tk := range res.Tracks {
		if _, fy := tk.Box.Foot(); tk.Label == "car" && tk.Box.X2 < 0.5 && (fy > 0.645 || tk.Occluded) {
			t.Fatalf("still anchored after %v: foot y %.3f occluded %v", cfg.MaxOccluded, fy, tk.Occluded)
		}
	}
}

// A new track is never Occluded: its box is the detection as seen, even when something
// closer overlaps its bottom (a parked car behind the foreground car at startup).
func TestNewTrackNotOccluded(t *testing.T) {
	t.Parallel()
	r := newRun(t)
	foreground := box("car", 0.96, 0.53, 0.77, 0.57, 0.44)
	behind := box("car", 0.85, 0.75, 0.58, 0.18, 0.15)
	res := r.step(0, foreground, behind)
	for _, tk := range res.Started {
		if tk.Occluded {
			t.Fatalf("new track %d marked occluded", tk.ID)
		}
	}
}
