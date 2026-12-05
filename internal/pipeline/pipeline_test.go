package pipeline

import (
	"context"
	"errors"
	"slices"
	"sync"
	"sync/atomic"
	"testing"
	"time"

	"github.com/eduardpaul/goculus/internal/detect"
	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/scene"
	"github.com/eduardpaul/goculus/internal/source"
	"github.com/eduardpaul/goculus/internal/track"
)

// fakeSource hands out a new 1280×720 frame on every call.
type fakeSource struct {
	name string
	mu   sync.Mutex
	seq  uint64
}

func (s *fakeSource) Run(ctx context.Context) { <-ctx.Done() }
func (s *fakeSource) Name() string            { return s.name }
func (s *fakeSource) Latest(seq uint64) *source.Frame {
	s.mu.Lock()
	defer s.mu.Unlock()
	s.seq++
	return &source.Frame{Cam: s.name, Seq: s.seq, Time: time.Now(), W: 1280, H: 720, RGB: make([]byte, 8)}
}

// fakeDetector sees a car in the middle of every frame; it fails on call failAt.
type fakeDetector struct {
	batch  int
	calls  *atomic.Int32
	failAt int32
}

func (d fakeDetector) Input() detect.InputSpec { return detect.InputSpec{Size: 640, Batch: d.batch} }
func (d fakeDetector) String() string          { return "fake" }
func (d fakeDetector) Close() error            { return nil }
func (d fakeDetector) Detect(_ context.Context, frames [][]byte, _ float32, _ map[int]bool) ([][]detect.Det, error) {
	if n := d.calls.Add(1); n == d.failAt {
		return nil, errors.New("device gone")
	}
	out := make([][]detect.Det, len(frames))
	for i := range frames {
		// model-input coordinates: a 16:9 frame fills y 140–500 of 640
		out[i] = []detect.Det{{Class: 2, Label: "car", Score: 0.9, X1: 0.45, Y1: 0.45, X2: 0.55, Y2: 0.55}}
	}
	return out, nil
}

func testConfig(calls *atomic.Int32, failAt int32, retry bool, opens *atomic.Int32) Config {
	return Config{
		Cameras: []Camera{
			{Name: "a", Scene: &scene.Config{Cam: "a", Zones: []scene.ZoneConfig{{Name: "all",
				Polygon: geom.Polygon{{X: 0, Y: 0}, {X: 1, Y: 0}, {X: 1, Y: 1}, {X: 0, Y: 1}}}}}},
			{Name: "b"},
		},
		Open: func() (detect.Detector, error) {
			opens.Add(1)
			return fakeDetector{batch: 2, calls: calls, failAt: failAt}, nil
		},
		Retry:     retry,
		FPS:       50,
		Track:     track.DefaultConfig(50),
		MinScore:  0.1,
		newSource: func(c source.Config) frameSource { return &fakeSource{name: c.Name} },
	}
}

func TestRun(t *testing.T) {
	t.Parallel()
	var calls, opens atomic.Int32
	ctx, cancel := context.WithTimeout(context.Background(), 600*time.Millisecond)
	defer cancel()
	var mu sync.Mutex
	got := map[string]int{}
	var zoneEnter, batched bool
	cfg := testConfig(&calls, 0, true, &opens)
	cfg.NoFrames = 50 * time.Millisecond // frames keep coming: never an empty update
	err := Run(ctx, cfg, func(r Result) {
		mu.Lock()
		defer mu.Unlock()
		if r.Frame == nil {
			t.Errorf("empty update of %s while frames come", r.Cam)
			return
		}
		got[r.Cam]++
		batched = batched || r.Batch == 2
		if len(r.Dets) != 1 || r.Dets[0].Y1 < 0.3 { // unboxed: 0.45 of the input → ~0.4 of the frame
			t.Errorf("dets %+v", r.Dets)
		}
		if r.Scene != nil {
			for _, e := range r.Scene.Events {
				zoneEnter = zoneEnter || e.Type == scene.EventZoneEnter
			}
		}
		if r.Cam == "b" && r.Scene != nil {
			t.Error("camera b has no scene")
		}
	})
	if err != nil {
		t.Fatal(err)
	}
	if got["a"] < 5 || got["b"] < 5 || !batched || !zoneEnter {
		t.Fatalf("frames %v, batched %v, zone.enter %v", got, batched, zoneEnter)
	}
}

func TestRunReopensDetector(t *testing.T) {
	t.Parallel()
	var calls, opens atomic.Int32
	ctx, cancel := context.WithTimeout(context.Background(), 3*time.Second)
	defer cancel()
	var statuses []Status
	cfg := testConfig(&calls, 3, true, &opens)
	cfg.OnStatus = func(s Status) { statuses = append(statuses, s) }
	frames := 0
	err := Run(ctx, cfg, func(Result) {
		if frames++; frames > 20 {
			cancel()
		}
	})
	if err != nil || opens.Load() != 2 || frames <= 20 {
		t.Fatalf("err %v, opened %d times, %d frames", err, opens.Load(), frames)
	}
	if len(statuses) != 3 || !statuses[0].Detecting || statuses[1].Detecting || !statuses[2].Detecting {
		t.Fatalf("statuses %+v", statuses)
	}
}

func TestRunWithoutRetryReturnsError(t *testing.T) {
	t.Parallel()
	var calls, opens atomic.Int32
	err := Run(context.Background(), testConfig(&calls, 2, false, &opens), func(Result) {})
	if err == nil || err.Error() != "device gone" {
		t.Fatalf("err = %v", err)
	}
}

// pausingSource hands out a frame every every, and none between stop and resume
// (since its creation).
type pausingSource struct {
	fakeSource
	start               time.Time
	every, stop, resume time.Duration
	last                time.Time
}

func (s *pausingSource) Latest(seq uint64) *source.Frame {
	now := time.Now()
	if at := now.Sub(s.start); (at >= s.stop && at < s.resume) || now.Sub(s.last) < s.every {
		return nil
	}
	s.last = now
	return s.fakeSource.Latest(seq)
}

func TestRunEndsTracksOfCameraWithoutFrames(t *testing.T) {
	t.Parallel()
	var calls, opens atomic.Int32
	cfg := testConfig(&calls, 0, true, &opens)
	cfg.Cameras = cfg.Cameras[:1] // a, with a zone over the whole image
	cfg.Track.MaxLost = 100 * time.Millisecond
	cfg.NoFrames = 300 * time.Millisecond
	// A slow camera (a frame every 200 ms, as with keyframes) is not blind; then it
	// sends nothing for a second, and comes back.
	cfg.newSource = func(c source.Config) frameSource {
		return &pausingSource{fakeSource: fakeSource{name: c.Name}, start: time.Now(),
			every: 200 * time.Millisecond, stop: 700 * time.Millisecond, resume: 1700 * time.Millisecond}
	}
	ctx, cancel := context.WithTimeout(context.Background(), 2500*time.Millisecond)
	defer cancel()
	type ev struct {
		frame bool
		typ   scene.EventType
		why   string
	}
	var evs []ev
	var empties int
	var firstEmpty, lastFrameBefore time.Time
	var occupied []int
	err := Run(ctx, cfg, func(r Result) {
		if r.Frame == nil {
			if empties++; empties == 1 {
				firstEmpty = time.Now()
			}
		} else if empties == 0 {
			lastFrameBefore = r.Frame.Time
		}
		for _, e := range r.Scene.Events {
			evs = append(evs, ev{r.Frame != nil, e.Type, e.Reason})
		}
		for _, z := range r.Scene.Zones {
			occupied = append(occupied, z.Counts["car"])
		}
	})
	if err != nil {
		t.Fatal(err)
	}
	want := []ev{
		{true, scene.EventObjectStart, ""}, {true, scene.EventZoneEnter, ""},
		{false, scene.EventZoneLeave, scene.ReasonNoFrames}, {false, scene.EventObjectEnd, scene.ReasonNoFrames},
		{true, scene.EventObjectStart, ""}, {true, scene.EventZoneEnter, ""},
	}
	if len(evs) != len(want) {
		t.Fatalf("events %+v, want %+v", evs, want)
	}
	for i := range want {
		if evs[i] != want[i] {
			t.Fatalf("events %+v, want %+v", evs, want)
		}
	}
	if d := firstEmpty.Sub(lastFrameBefore); d < cfg.NoFrames || d > cfg.NoFrames+200*time.Millisecond {
		t.Errorf("first empty update %s after the last frame, want just after %s", d, cfg.NoFrames)
	}
	// ~0.7 s without frames from 0.3 s after the last one, one per frame interval (20 ms):
	// about 35, never one per tick (10 ms).
	if empties < 20 || empties > 50 {
		t.Errorf("%d empty updates", empties)
	}
	if !slices.Equal(occupied, []int{0, 1, 0, 1}) { // the first is the initial state
		t.Errorf("occupancy %v, want the zone emptied while blind", occupied)
	}
}
