package person

import (
	"math/rand/v2"
	"testing"
	"time"

	"github.com/eduardpaul/goculus/internal/detect"
	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/sim"
)

// scene is a camera like the synthetic backyard's with one person in it.
func scene(t *testing.T, kind string, height float64, path []sim.Waypoint) *sim.Scene {
	t.Helper()
	sc := &sim.Scene{
		Camera: sim.Camera{PosY: []float64{0.8, -0.8, 5}, LookY: []float64{5.5, 7, 0}, HFOV: 105, Width: 1280, Height: 720},
		FPS:    5, Duration: path[len(path)-1].T,
		People: []sim.Person{{Name: kind, Kind: kind, Height: height, Path: path}},
	}
	if err := sc.Init(); err != nil {
		t.Fatal(err)
	}
	return sc
}

// metrology calibrates heights for the scene's camera (exact marks: the calibration's
// own errors are tested in internal/geom).
func metrology(t *testing.T, c *sim.Camera) *geom.Metrology {
	t.Helper()
	pr := func(x, y, z float64) geom.Point {
		px, py, _, _ := c.Project(sim.Vec3{X: x, Y: y, Z: z})
		return geom.Point{X: px, Y: py}
	}
	var img, gnd []geom.Point
	for _, m := range [][2]float64{{0, 4.1}, {5, 4.1}, {5, 13.2}, {0, 13.2}, {8.4, 2.4}} {
		img, gnd = append(img, pr(m[0], m[1], 0)), append(gnd, geom.Point{X: m[0], Y: m[1]})
	}
	h, _, err := geom.FitHomography(img, gnd)
	if err != nil {
		t.Fatal(err)
	}
	m, _, err := geom.NewMetrology(h, 16.0/9, []geom.VerticalRef{
		{Bottom: pr(0, 15, 0), Top: pr(0, 15, 2.4), Height: 2.4},
		{Bottom: pr(9.2, 12.3, 0), Top: pr(9.2, 12.3, 2.3), Height: 2.3},
	})
	if err != nil {
		t.Fatal(err)
	}
	return m
}

// observeAll runs the scene through the simulated detector (noise as YOLO on a 640 input)
// and Observe, with heights measured from the noisy boxes, as goculus does; without
// keypoints when pose is false (a camera without a pose model).
func observeAll(t *testing.T, sc *sim.Scene, seed uint64, pose bool) (*Tracker, map[Posture]int) {
	t.Helper()
	rng := rand.New(rand.NewPCG(seed, 1))
	m := metrology(t, &sc.Camera)
	tr := &Tracker{}
	postures := map[Posture]int{}
	for i := range sc.Frames() {
		truth := sc.Truth(i)
		for _, d := range truth.Detections(rng, sim.DefaultNoise) {
			if !pose {
				d.Keypoints = nil
			}
			cx := float64(d.X1+d.X2) / 2
			h := m.HeightToRow(geom.Point{X: cx, Y: float64(d.Y2)}, float64(d.Y1))
			o := Observe(d, 16.0/9, h)
			postures[o.Posture]++
			tr.Add(o)
		}
	}
	return tr, postures
}

func walk(from, to sim.P2, secs float64, posture sim.Posture) []sim.Waypoint {
	return []sim.Waypoint{
		{T: 0, At: from, Posture: posture},
		{T: time.Duration(secs * float64(time.Second)), At: to, Posture: posture},
	}
}

func TestClassifies(t *testing.T) {
	t.Parallel()
	tests := []struct {
		name    string
		kind    string
		height  float64
		path    []sim.Waypoint
		want    Class
		posture Posture
	}{
		{"adult walking", "adult", 1.78, walk(sim.P2{2, 1}, sim.P2{7, 9}, 8, sim.Stand), Adult, Standing},
		{"short adult", "adult", 1.55, walk(sim.P2{6, 3}, sim.P2{6, 10}, 8, sim.Stand), Adult, Standing},
		{"child walking", "child", 1.15, walk(sim.P2{8, 6}, sim.P2{5, 9}, 6, sim.Stand), Child, Standing},
		{"toddler walking", "toddler", 0.85, walk(sim.P2{3, 1}, sim.P2{2.6, 4.4}, 7, sim.Stand), Child, Standing},
		{"toddler crawling", "toddler", 0.8, walk(sim.P2{8.5, 7}, sim.P2{5.4, 7.2}, 15, sim.Crawl), Child, Lying},
	}
	for _, tt := range tests {
		t.Run(tt.name, func(t *testing.T) {
			t.Parallel()
			tr, postures := observeAll(t, scene(t, tt.kind, tt.height, tt.path), 7, true)
			if tr.Class() != tt.want {
				t.Errorf("class %q (score %.2f), want %q; postures %v", tr.Class(), tr.Score(), tt.want, postures)
			}
			if tr.Posture() != tt.posture {
				t.Errorf("posture %q, want %q; postures %v", tr.Posture(), tt.posture, postures)
			}
		})
	}
}

// An adult crouching for a long time (cleaning the pool's edge) stays an adult: crouched
// frames give no height or leg evidence, and the walk in gives adult evidence.
func TestCrouchingAdultStaysAdult(t *testing.T) {
	t.Parallel()
	path := []sim.Waypoint{
		{T: 0, At: sim.P2{9, 2}},
		{T: 6 * time.Second, At: sim.P2{5.4, 10}},
		{T: 7 * time.Second, At: sim.P2{5.3, 10}, Posture: sim.Crouch},
		{T: 40 * time.Second, At: sim.P2{5.3, 10}, Posture: sim.Crouch},
	}
	tr, postures := observeAll(t, scene(t, "adult", 1.65, path), 11, true)
	if tr.Class() != Adult || tr.Posture() != Crouched {
		t.Fatalf("class %q (%.2f) posture %q, want adult crouching; postures %v", tr.Class(), tr.Score(), tr.Posture(), postures)
	}
}

func TestObserveNeedsTorso(t *testing.T) {
	t.Parallel()
	if o := Observe(detect.Det{Keypoints: make([]detect.Keypoint, 17)}, 1.78, 1.7); o.Posture != Unknown || o.Height != 0 {
		t.Fatalf("no keypoints seen: %+v", o)
	}
	if o := Observe(detect.Det{}, 1.78, 1.7); o.Posture != Unknown {
		t.Fatalf("nil keypoints: %+v", o)
	}
	var tr Tracker
	tr.Add(Observation{})
	if tr.Class() != Undecided || tr.Score() != 0.5 {
		t.Fatal("no evidence decided something")
	}
}

// Without a pose model, the box's height decides people seen standing; a crawler stays
// undecided (guards treat that as a child), and an adult crouching for 30 s stays adult.
func TestClassifiesWithoutPose(t *testing.T) {
	t.Parallel()
	crouch := []sim.Waypoint{
		{T: 0, At: sim.P2{9, 2}},
		{T: 6 * time.Second, At: sim.P2{5.4, 10}},
		{T: 7 * time.Second, At: sim.P2{5.3, 10}, Posture: sim.Crouch},
		{T: 40 * time.Second, At: sim.P2{5.3, 10}, Posture: sim.Crouch},
	}
	tests := []struct {
		name   string
		kind   string
		height float64
		path   []sim.Waypoint
		want   Class
	}{
		{"adult walking", "adult", 1.78, walk(sim.P2{2, 1}, sim.P2{7, 9}, 8, sim.Stand), Adult},
		{"short adult", "adult", 1.55, walk(sim.P2{6, 3}, sim.P2{6, 10}, 8, sim.Stand), Adult},
		{"child walking", "child", 1.15, walk(sim.P2{8, 6}, sim.P2{5, 9}, 6, sim.Stand), Child},
		{"toddler walking", "toddler", 0.85, walk(sim.P2{3, 1}, sim.P2{2.6, 4.4}, 7, sim.Stand), Child},
		{"toddler crawling", "toddler", 0.8, walk(sim.P2{8.5, 7}, sim.P2{5.4, 7.2}, 15, sim.Crawl), Undecided},
		{"adult crouching", "adult", 1.65, crouch, Adult},
	}
	for _, tt := range tests {
		t.Run(tt.name, func(t *testing.T) {
			t.Parallel()
			for _, seed := range []uint64{7, 8, 9} {
				tr, postures := observeAll(t, scene(t, tt.kind, tt.height, tt.path), seed, false)
				if tr.Class() != tt.want {
					t.Errorf("seed %d: class %q (score %.2f, height %.2f), want %q; postures %v",
						seed, tr.Class(), tr.Score(), tr.Height(), tt.want, postures)
				}
			}
		})
	}
}

func TestObserveBox(t *testing.T) {
	t.Parallel()
	narrow := detect.Det{X1: 0.50, X2: 0.52, Y1: 0.3, Y2: 0.6} // 0.02·16/9 / 0.3 = 0.12
	wide := detect.Det{X1: 0.50, X2: 0.60, Y1: 0.4, Y2: 0.6}   // 0.89
	if o := Observe(narrow, 16.0/9, 1.7); o.Posture != Standing || o.Height != 1.7 {
		t.Fatalf("narrow box: %+v", o)
	}
	if o := Observe(wide, 16.0/9, 1.0); o.Posture != Unknown || o.Height != 0 {
		t.Fatalf("wide box: %+v", o)
	}
	if o := Observe(narrow, 16.0/9, 0); o.Posture != Unknown {
		t.Fatalf("no height calibration: %+v", o)
	}
}
