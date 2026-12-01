package track

import (
	"fmt"
	"testing"
	"time"

	"github.com/eduardpaul/goculus/internal/detect"
)

var t0 = time.Date(2026, 12, 1, 12, 0, 0, 0, time.UTC)

const fps = 5

func at(frame int) time.Time { return t0.Add(time.Duration(frame) * time.Second / fps) }

// box of size w×h centred at (cx, cy), normalized.
func box(label string, score, cx, cy, w, h float32) detect.Det {
	return detect.Det{
		Class: detect.ClassID(label), Label: label, Score: score,
		X1: cx - w/2, Y1: cy - h/2, X2: cx + w/2, Y2: cy + h/2,
	}
}

type run struct {
	t       *testing.T
	tr      *Tracker
	started map[int]string
	ended   map[int]bool
}

func newRun(t *testing.T) *run {
	t.Helper()
	return &run{t: t, tr: New(DefaultConfig(fps)), started: map[int]string{}, ended: map[int]bool{}}
}

func (r *run) step(frame int, dets ...detect.Det) Result {
	r.t.Helper()
	res := r.tr.Update(dets, at(frame))
	for _, s := range res.Started {
		if _, dup := r.started[s.ID]; dup {
			r.t.Fatalf("frame %d: track %d started twice", frame, s.ID)
		}
		r.started[s.ID] = s.Label
	}
	for _, e := range res.Ended {
		if r.ended[e.ID] {
			r.t.Fatalf("frame %d: track %d ended twice", frame, e.ID)
		}
		r.ended[e.ID] = true
	}
	return res
}

func ids(res Result, state State) []int {
	var out []int
	for _, tk := range res.Tracks {
		if tk.State == state {
			out = append(out, tk.ID)
		}
	}
	return out
}

// A person walking right across the image keeps one ID, and the velocity is right.
func TestWalkKeepsID(t *testing.T) {
	r := newRun(t)
	var res Result
	for f := 0; f < 30; f++ {
		res = r.step(f, box("person", 0.85, 0.1+0.02*float32(f), 0.6, 0.08, 0.3))
	}
	if len(r.started) != 1 {
		t.Fatalf("started %d tracks, want 1: %v", len(r.started), r.started)
	}
	if got := ids(res, StateTracked); len(got) != 1 {
		t.Fatalf("tracked %v", got)
	}
	// 0.02 per frame at 5 fps = 0.1 image widths per second
	if vx := res.Tracks[0].VX; vx < 0.08 || vx > 0.12 {
		t.Fatalf("VX %v, want ≈ 0.1", vx)
	}
	fx, _ := res.Tracks[0].Box.Foot()
	if want := float32(0.1 + 0.02*29); fx < want-0.02 || fx > want+0.02 {
		t.Fatalf("foot x %v, want ≈ %v", fx, want)
	}
}

// Missed for 3 frames (0.6 s), then seen again further on: same ID, it was Lost meanwhile.
func TestGapSameID(t *testing.T) {
	r := newRun(t)
	x := func(f int) float32 { return 0.2 + 0.02*float32(f) }
	for f := 0; f < 10; f++ {
		r.step(f, box("person", 0.8, x(f), 0.6, 0.08, 0.3))
	}
	for f := 10; f < 13; f++ {
		res := r.step(f)
		if got := ids(res, StateLost); len(got) != 1 {
			t.Fatalf("frame %d: lost %v, want one", f, got)
		}
	}
	for f := 13; f < 20; f++ {
		r.step(f, box("person", 0.8, x(f), 0.6, 0.08, 0.3))
	}
	if len(r.started) != 1 || len(r.ended) != 0 {
		t.Fatalf("started %v ended %v", r.started, r.ended)
	}
}

// Half hidden: the score drops to 0.3 (below High) for a while. The low-score pass keeps
// the track Tracked; a low detection alone never starts a track.
func TestLowScoreKeepsTrack(t *testing.T) {
	r := newRun(t)
	for f := 0; f < 5; f++ {
		r.step(f, box("person", 0.8, 0.5, 0.6, 0.1, 0.3))
	}
	for f := 5; f < 15; f++ {
		res := r.step(f, box("person", 0.3, 0.5, 0.6, 0.1, 0.3), box("cat", 0.3, 0.2, 0.8, 0.05, 0.05))
		if got := ids(res, StateTracked); len(got) != 1 {
			t.Fatalf("frame %d: tracked %v, want just the person", f, got)
		}
	}
	if len(r.started) != 1 {
		t.Fatalf("started %v", r.started)
	}
}

// A single-frame false positive never gets an ID; two frames in a row do.
func TestConfirmation(t *testing.T) {
	r := newRun(t)
	r.step(0) // the first frame confirms at once, so start empty
	r.step(1, box("dog", 0.9, 0.5, 0.5, 0.1, 0.1))
	r.step(2)
	r.step(3)
	if len(r.started) != 0 {
		t.Fatalf("one-frame detection started %v", r.started)
	}
	res := r.step(4, box("dog", 0.9, 0.5, 0.5, 0.1, 0.1))
	if len(res.Started) != 0 {
		t.Fatal("started after one frame")
	}
	res = r.step(5, box("dog", 0.9, 0.5, 0.5, 0.1, 0.1))
	if len(res.Started) != 1 || res.Started[0].ID != 1 {
		t.Fatalf("second frame: started %+v, want ID 1", res.Started)
	}
}

// Gone for longer than MaxLost (3 s = 15 frames): ends once, and coming back is a new ID.
func TestExpiry(t *testing.T) {
	r := newRun(t)
	for f := 0; f < 5; f++ {
		r.step(f, box("person", 0.8, 0.5, 0.6, 0.1, 0.3))
	}
	endedAt := -1
	for f := 5; f < 30; f++ {
		if res := r.step(f); len(res.Ended) > 0 && endedAt < 0 {
			endedAt = f
		}
	}
	// last seen at frame 4 (0.8 s); ends when more than 3 s have passed: frame 20 (4.0 s)
	if endedAt != 20 {
		t.Fatalf("ended at frame %d, want 20", endedAt)
	}
	r.step(30, box("person", 0.8, 0.5, 0.6, 0.1, 0.3))
	r.step(31, box("person", 0.8, 0.5, 0.6, 0.1, 0.3))
	if len(r.started) != 2 {
		t.Fatalf("started %v, want a second ID", r.started)
	}
}

// Two people crossing (overlapping at the middle) keep their own IDs.
func TestCrossing(t *testing.T) {
	r := newRun(t)
	var res Result
	for f := 0; f < 30; f++ {
		a := box("person", 0.85, 0.2+0.02*float32(f), 0.60, 0.08, 0.3) // left → right
		b := box("person", 0.85, 0.8-0.02*float32(f), 0.64, 0.08, 0.3) // right → left
		res = r.step(f, a, b)
	}
	if len(r.started) != 2 {
		t.Fatalf("started %v, want 2", r.started)
	}
	for _, tk := range res.Tracks {
		// ID 1 was the left one (first in the list on frame 0): it must have moved right.
		if tk.ID == 1 && tk.VX <= 0 || tk.ID == 2 && tk.VX >= 0 {
			t.Fatalf("IDs swapped: %+v", res.Tracks)
		}
	}
}

// A cat sitting where a person stands is a different object.
func TestSameClass(t *testing.T) {
	r := newRun(t)
	for f := 0; f < 5; f++ {
		r.step(f, box("person", 0.8, 0.5, 0.6, 0.1, 0.3), box("cat", 0.8, 0.5, 0.6, 0.1, 0.3))
	}
	if len(r.started) != 2 {
		t.Fatalf("started %v", r.started)
	}
}

// A car parked for a while; another drives past in front of it, hiding it for a few
// frames. The parked car must keep its ID (and stay put), not follow the passing car out
// of the image. Seen live on the doorbell: without gating every passing car took the ID of
// the parked car it covered.
func TestPassingCarDoesNotStealParked(t *testing.T) {
	for _, speed := range []float32{0.07, 0.15, 0.2, 0.25, 0.3} {
		t.Run(fmt.Sprintf("speed %.2f", speed), func(t *testing.T) { passingCar(t, speed) })
	}
}

func passingCar(t *testing.T, speed float32) {
	// Sizes from the doorbell log: parked car foot (0.378, 0.633), passing car foot ≈ 0.74
	// (closer to the camera: bigger, lower). speed is image widths per frame (5 fps).
	r := newRun(t)
	parked := box("car", 0.9, 0.378, 0.567, 0.13, 0.13)
	f := 0
	for ; f < 50; f++ { // 10 s parked
		r.step(f, parked)
	}
	parkedID := 1
	// While the passing car covers the parked one (|dx| < 0.15) only it is detected.
	for x := float32(1.0); x > -0.25; x -= speed {
		moving := box("car", 0.9, x, 0.63, 0.30, 0.22)
		if d := x - 0.378; d > -0.15 && d < 0.15 {
			r.step(f, moving)
		} else {
			r.step(f, parked, moving)
		}
		f++
	}
	var res Result
	for end := f + 20; f < end; f++ {
		res = r.step(f, parked)
	}
	var got *Track
	for i := range res.Tracks {
		if res.Tracks[i].State == StateTracked {
			got = &res.Tracks[i]
		}
	}
	if got == nil || got.ID != parkedID {
		t.Fatalf("parked car is now %+v, want ID %d (started %v, ended %v)", got, parkedID, r.started, r.ended)
	}
	if fx, _ := got.Box.Foot(); fx < 0.36 || fx > 0.40 {
		t.Fatalf("parked car moved to %v", fx)
	}
}

// A parked car must keep its track when another car's box shows up shifted along the
// street while the parked one isn't seen (a car driving past covers it). Seen live on a
// street camera: without the gate, the parked track took the passing car and followed it
// out of the image. Wide, short boxes are where this happens: the Kalman noise scales with
// the box height, so a still car is certain of its place to a few hundredths, while a box
// shifted by 40 % of its width still overlaps enough to match by IoU (IoU 0.45, fused
// cost 0.59 < 0.8). The gate rejects it (squared distance ≈ 280 ≫ 9.21).
func TestGateRejectsJump(t *testing.T) {
	for _, tc := range []struct {
		gate      float64
		wantMoved bool
	}{{0, true}, {9.21, false}} {
		t.Run(fmt.Sprintf("gate %v", tc.gate), func(t *testing.T) {
			t.Parallel()
			cfg := DefaultConfig(fps)
			cfg.Gate = tc.gate
			r := &run{t: t, tr: New(cfg), started: map[int]string{}, ended: map[int]bool{}}
			for f := range 50 {
				r.step(f, box("car", 0.9, 0.50, 0.60, 0.40, 0.10))
			}
			res := r.step(50, box("car", 0.9, 0.65, 0.60, 0.40, 0.10))
			var fx float32
			for _, tk := range res.Tracks {
				if tk.ID == 1 {
					fx, _ = tk.Box.Foot()
				}
			}
			if moved := fx > 0.53; moved != tc.wantMoved {
				t.Fatalf("parked car foot x = %.3f; moved = %v, want %v", fx, moved, tc.wantMoved)
			}
		})
	}
}

// oneID runs a person's boxes (one per frame) and returns the IDs they were given, and
// whether the last frame had them tracked.
func oneID(t *testing.T, cfg Config, boxes []detect.Det) (map[int]bool, bool) {
	t.Helper()
	r := &run{t: t, tr: New(cfg), started: map[int]string{}, ended: map[int]bool{}}
	seen := map[int]bool{}
	tracked := false
	for f, b := range boxes {
		tracked = false
		for _, tk := range r.step(f, b).Tracks {
			if tk.State == StateTracked {
				seen[tk.ID], tracked = true, true
			}
		}
	}
	return seen, tracked
}

// A child standing still for 10 s breaks into a run: at 5 fps each frame moves them about
// 0.4 of their height, more than their width, so boxes don't overlap from frame to frame.
// Without GateSlack and FarMatch the track breaks every frame.
func TestStandingStartRun(t *testing.T) {
	t.Parallel()
	const w, h = 0.02, 0.10
	var boxes []detect.Det
	for range 50 {
		boxes = append(boxes, box("person", 0.85, 0.70, 0.50, w, h))
	}
	for i := 1; i <= 12; i++ { // 0.4 h per frame, leftwards (x in widths: h·9/16)
		boxes = append(boxes, box("person", 0.85, 0.70-float32(i)*0.4*h*9/16, 0.50, w, h))
	}
	cfg := DefaultConfig(fps)
	cfg.Aspect = 16.0 / 9
	if ids, tracked := oneID(t, cfg, boxes); len(ids) != 1 || !tracked {
		t.Fatalf("IDs %v, tracked at the end %v; want one, tracked", ids, tracked)
	}
	cfg.GateSlack, cfg.FarMatch, cfg.GateFloor = nil, 0, 0
	if ids, tracked := oneID(t, cfg, boxes); len(ids) == 1 && tracked {
		t.Fatal("without slack and far matching the run is followed: the test doesn't test anything")
	}
}

// Crouching halves the box and moves its centre down by a quarter of the height; the feet
// stay. The track goes on.
func TestCrouchKeepsID(t *testing.T) {
	t.Parallel()
	var boxes []detect.Det
	for range 30 {
		boxes = append(boxes, box("person", 0.85, 0.5, 0.50, 0.05, 0.20))
	}
	for range 30 {
		boxes = append(boxes, box("person", 0.85, 0.5, 0.55, 0.07, 0.10))
	}
	cfg := DefaultConfig(fps)
	cfg.Aspect = 16.0 / 9
	if ids, tracked := oneID(t, cfg, boxes); len(ids) != 1 || !tracked {
		t.Fatalf("IDs %v, tracked at the end %v; want one, tracked", ids, tracked)
	}
}

// A toddler crawling far away is 15 px tall; the detector's jitter of a few pixels is a
// large part of that. GateFloor keeps the track.
func TestTinyJitterKeepsID(t *testing.T) {
	t.Parallel()
	jitter := []float32{0, 0.004, -0.003, 0.005, -0.004, 0.002, -0.005, 0.003}
	var boxes []detect.Det
	for i := range 80 {
		j := jitter[i%len(jitter)]
		boxes = append(boxes, box("person", 0.85, 0.55-float32(i)*0.0007+j, 0.47+j/2, 0.02, 0.02+j))
	}
	cfg := DefaultConfig(fps)
	cfg.Aspect = 16.0 / 9
	if ids, tracked := oneID(t, cfg, boxes); len(ids) != 1 || !tracked {
		t.Fatalf("IDs %v, tracked at the end %v; want one, tracked", ids, tracked)
	}
}
