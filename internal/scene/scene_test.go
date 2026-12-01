package scene

import (
	"math"
	"slices"
	"testing"
	"time"

	"github.com/eduardpaul/goculus/internal/detect"
	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/track"
)

var t0 = time.Date(2026, 12, 1, 12, 0, 0, 0, time.UTC)

const fps = 5

func at(f int) time.Time { return t0.Add(time.Duration(f) * time.Second / fps) }

// tk is a tracked object with its foot at (x, y), box h tall, moving at (vx, vy) per s.
func tk(id int, label string, x, y, h, vx, vy float64) track.Track {
	return track.Track{
		ID: id, Class: detect.ClassID(label), Label: label, State: track.StateTracked,
		Box: detect.Det{Label: label, Score: 0.9, X1: float32(x - h/4), X2: float32(x + h/4), Y1: float32(y - h), Y2: float32(y)},
		VX:  float32(vx), VY: float32(vy), First: t0,
	}
}

// recorder feeds frames and keeps every event.
type recorder struct {
	t      *testing.T
	s      *Scene
	events []Event
	points map[string][]PointState
	zones  []ZoneState
	last   Output
}

func newRecorder(t *testing.T, cfg Config) *recorder {
	t.Helper()
	s, err := New(cfg)
	if err != nil {
		t.Fatal(err)
	}
	return &recorder{t: t, s: s, points: map[string][]PointState{}}
}

func (r *recorder) frame(f int, res track.Result) {
	r.t.Helper()
	for i := range res.Tracks {
		res.Tracks[i].Last = at(f)
	}
	out := r.s.Update(at(f), res)
	r.events = append(r.events, out.Events...)
	for _, p := range out.Points {
		r.points[p.Point] = append(r.points[p.Point], p)
	}
	r.zones = append(r.zones, out.Zones...)
	r.last = out
}

func (r *recorder) find(typ EventType, id int) []Event {
	var out []Event
	for _, e := range r.events {
		if e.Type == typ && e.ID == id {
			out = append(out, e)
		}
	}
	return out
}

var street = ZoneConfig{
	Name:       "street",
	Polygon:    geom.Polygon{{X: 0, Y: 0.45}, {X: 1, Y: 0.45}, {X: 1, Y: 0.8}, {X: 0, Y: 0.8}},
	Labels:     []string{"car"},
	Stationary: 30 * time.Second,
}

// Someone drives in and parks: zone.enter, object.stationary and zone.stationary, all
// with arrived: true. A car parked since the start gives arrived: false.
func TestParking(t *testing.T) {
	t.Parallel()
	r := newRecorder(t, Config{Cam: "door", Zones: []ZoneConfig{street}})
	f := 0
	for ; f < 15; f++ { // car 2 drives in from the right (0.1 widths/s), car 1 is parked
		x := 1.05 - 0.02*float64(f)
		r.frame(f, track.Result{Tracks: []track.Track{tk(1, "car", 0.38, 0.63, 0.13, 0, 0), tk(2, "car", x, 0.70, 0.15, -0.1, 0)}})
	}
	for ; f < 5*60; f++ { // both still for a minute
		r.frame(f, track.Result{Tracks: []track.Track{tk(1, "car", 0.38, 0.63, 0.13, 0, 0), tk(2, "car", 0.77, 0.70, 0.15, 0, 0)}})
	}
	for id, arrived := range map[int]bool{1: false, 2: true} {
		enter := r.find(EventZoneEnter, id)
		still := r.find(EventObjectStationary, id)
		parked := r.find(EventZoneStationary, id)
		if len(enter) != 1 || len(still) != 1 || len(parked) != 1 {
			t.Fatalf("car %d: %d enter, %d stationary, %d zone.stationary; want 1 each", id, len(enter), len(still), len(parked))
		}
		if parked[0].Arrived != arrived || parked[0].Zone != "street" || parked[0].StillFor < 30 {
			t.Fatalf("car %d: zone.stationary %+v, want arrived %v", id, parked[0], arrived)
		}
	}
	// car 2: stationary 10 s after stopping (frame 15 → ~frame 65), zone.stationary 30 s after
	if got := r.find(EventZoneStationary, 2)[0].TS.Sub(at(15)); got < 30*time.Second || got > 31*time.Second {
		t.Fatalf("car 2 parked after %v, want ~30 s", got)
	}
	if occ := r.zones[len(r.zones)-1]; occ.Counts["car"] != 2 {
		t.Fatalf("occupancy %+v", occ)
	}
}

// Moving again re-arms zone.stationary; a short stop doesn't count.
func TestMovingAgain(t *testing.T) {
	t.Parallel()
	r := newRecorder(t, Config{Cam: "door", Zones: []ZoneConfig{street}})
	f := 0
	run := func(n int, x, vx float64) {
		for end := f + n; f < end; f++ {
			r.frame(f, track.Result{Tracks: []track.Track{tk(1, "car", x, 0.7, 0.15, vx, 0)}})
		}
	}
	run(10, 0.5, -0.1) // drives
	run(5*40, 0.5, 0)  // parks 40 s
	run(10, 0.5, -0.1) // leaves the spot
	run(5*5, 0.4, 0)   // waits 5 s at a junction: not stationary
	run(10, 0.4, -0.1) // drives on
	run(5*40, 0.3, 0)  // parks again
	if got := len(r.find(EventZoneStationary, 1)); got != 2 {
		t.Fatalf("%d zone.stationary, want 2 (one per parking)", got)
	}
	if got := len(r.find(EventObjectMoving, 1)); got != 1 {
		t.Fatalf("%d object.moving, want 1", got)
	}
}

// Inertia: a single frame inside doesn't enter. Leave: lost for less than Leave keeps
// the membership; ending closes it.
func TestZoneInertiaAndLeave(t *testing.T) {
	t.Parallel()
	porch := ZoneConfig{Name: "porch", Polygon: geom.Polygon{{X: 0.4, Y: 0.6}, {X: 0.6, Y: 0.6}, {X: 0.6, Y: 1}, {X: 0.4, Y: 1}}}
	r := newRecorder(t, Config{Cam: "door", Zones: []ZoneConfig{porch}})
	r.frame(0, track.Result{Tracks: []track.Track{tk(1, "person", 0.5, 0.9, 0.3, 0, 0)}})
	r.frame(1, track.Result{Tracks: []track.Track{tk(1, "person", 0.3, 0.9, 0.3, 0, 0)}})
	if len(r.find(EventZoneEnter, 1)) != 0 {
		t.Fatal("entered after one frame inside")
	}
	f := 2
	for ; f < 8; f++ {
		r.frame(f, track.Result{Tracks: []track.Track{tk(1, "person", 0.5, 0.9, 0.3, 0, 0)}})
	}
	lost := tk(1, "person", 0.5, 0.9, 0.3, 0, 0)
	lost.State = track.StateLost
	for ; f < 15; f++ { // lost 1.4 s < Leave (3 s)
		r.frame(f, track.Result{Tracks: []track.Track{lost}})
	}
	if len(r.find(EventZoneEnter, 1)) != 1 || len(r.find(EventZoneLeave, 1)) != 0 {
		t.Fatalf("events %+v", r.events)
	}
	r.frame(f, track.Result{Ended: []track.Track{lost}})
	leave, end := r.find(EventZoneLeave, 1), r.find(EventObjectEnd, 1)
	if len(leave) != 1 || len(end) != 1 || !slices.Equal(end[0].Zones, []string{"porch"}) || leave[0].Dwell <= 0 {
		t.Fatalf("leave %+v end %+v", leave, end)
	}
	if len(r.s.objects) != 0 {
		t.Fatal("ended object kept")
	}
}

// A 6 m × 9 m lawn seen in perspective (see internal/geom tests), with four lights in its
// corners region.
var lawn = []GroundRef{
	{Image: geom.Point{X: 0.08, Y: 0.95}, Ground: geom.Point{X: 0, Y: 0}},
	{Image: geom.Point{X: 0.93, Y: 0.96}, Ground: geom.Point{X: 6, Y: 0}},
	{Image: geom.Point{X: 0.78, Y: 0.42}, Ground: geom.Point{X: 6, Y: 9}},
	{Image: geom.Point{X: 0.21, Y: 0.43}, Ground: geom.Point{X: 0, Y: 9}},
}

// imageOf finds the image point of a ground point (for building test tracks).
func imageOf(t *testing.T, g geom.Point) geom.Point {
	t.Helper()
	src, dst := make([]geom.Point, len(lawn)), make([]geom.Point, len(lawn))
	for i, r := range lawn {
		src[i], dst[i] = r.Ground, r.Image
	}
	h, _, err := geom.FitHomography(src, dst)
	if err != nil {
		t.Fatal(err)
	}
	p, _ := h.Apply(g)
	return p
}

// walker is a person walking on the lawn: ground position at frame f, and the image
// track (velocity in image units per second, from the next frame's position).
func walker(t *testing.T, id int, f int, from geom.Point, vx, vy float64) track.Track {
	t.Helper()
	sec := float64(f) / fps
	g0 := geom.Point{X: from.X + vx*sec, Y: from.Y + vy*sec}
	g1 := geom.Point{X: g0.X + vx*0.2, Y: g0.Y + vy*0.2}
	p0, p1 := imageOf(t, g0), imageOf(t, g1)
	return tk(id, "person", p0.X, p0.Y, 0.25, (p1.X-p0.X)/0.2, (p1.Y-p0.Y)/0.2)
}

func TestGroundPositionAndSpeed(t *testing.T) {
	t.Parallel()
	r := newRecorder(t, Config{Cam: "yard", Ground: lawn})
	for f := range 10 { // walking along y at 1.4 m/s from (2, 1)
		r.frame(f, track.Result{Tracks: []track.Track{walker(t, 1, f, geom.Point{X: 2, Y: 1}, 0, 1.4)}})
	}
	o := r.last.Objects[0]
	wantY := 1 + 1.4*9/fps
	if o.Ground == nil || math.Abs(o.Ground.X-2) > 0.02 || math.Abs(o.Ground.Y-wantY) > 0.02 {
		t.Fatalf("ground %+v, want (2, %.2f)", o.Ground, wantY)
	}
	if cats := r.last.Labels()["cat"]; cats != nil {
		t.Fatalf("cats %+v", cats)
	}
	if people := r.last.Labels()["person"]; len(people) != 1 || people[0].Ground == nil {
		t.Fatalf("people by label %+v", people)
	}
	if math.Abs(o.Speed-1.4) > 0.05 {
		t.Fatalf("speed %.2f m/s, want 1.4", o.Speed)
	}
	if o.State != StateMoving || !o.Arrived {
		t.Fatalf("state %q arrived %v", o.State, o.Arrived)
	}
}

// Lights follow: walking towards light 2 lights it before arriving (lead), with an ETA;
// the light behind stays on for Hold, then goes out. Two people light two lights.
func TestPointsFollowPeople(t *testing.T) {
	t.Parallel()
	lights := []PointConfig{
		{Name: "l1", Ground: &geom.Point{X: 1, Y: 1}, Radius: 2, Hold: 2 * time.Second},
		{Name: "l2", Ground: &geom.Point{X: 1, Y: 6}, Radius: 2, Hold: 2 * time.Second},
		{Name: "l3", Ground: &geom.Point{X: 5, Y: 6}, Radius: 2, Hold: 2 * time.Second},
	}
	r := newRecorder(t, Config{Cam: "yard", Ground: lawn, Points: lights})
	level := func(name string) float64 {
		ps := r.points[name]
		if len(ps) == 0 {
			return 0
		}
		return ps[len(ps)-1].Level
	}
	start := geom.Point{X: 1, Y: 1}
	f := 0
	for ; f < 5; f++ { // standing under l1
		r.frame(f, track.Result{Tracks: []track.Track{walker(t, 1, 0, start, 0, 0)}})
	}
	if level("l1") < 0.95 || level("l2") != 0 {
		t.Fatalf("under l1: l1 %.2f l2 %.2f", level("l1"), level("l2"))
	}
	// Walk to l2 at 1.4 m/s: 5 m in ~3.6 s.
	var l2OnAt float64 = -1
	var eta *float64
	for i := 0; i < 18; i++ {
		f++
		r.frame(f, track.Result{Tracks: []track.Track{walker(t, 1, i, start, 0, 1.4)}})
		if l2OnAt < 0 && level("l2") > 0 {
			l2OnAt = 1 + 1.4*float64(i)/fps
			eta = r.points["l2"][len(r.points["l2"])-1].ETA
		}
		if i == 8 && level("l1") < 0.9 { // 1.6 s in, 2.2 m from l1: out of its radius, held
			t.Fatalf("l1 dropped to %.2f within its hold", level("l1"))
		}
	}
	// Without lead, l2 would start at y = 4 (radius 2); with 1 s lead, 1.4 m earlier.
	if l2OnAt < 0 || l2OnAt > 3.0 {
		t.Fatalf("l2 came on at y = %.2f, want ≤ 3.0 (anticipating)", l2OnAt)
	}
	if eta == nil || *eta <= 0 || *eta > 4 {
		t.Fatalf("eta when l2 came on: %v", eta)
	}
	stand := geom.Point{X: 1, Y: 1 + 1.4*17/fps}
	for i := 0; i < 15; i++ { // 3 s standing near l2: l1 drops after Hold
		f++
		r.frame(f, track.Result{Tracks: []track.Track{walker(t, 1, 0, stand, 0, 0)}})
	}
	if level("l1") != 0 || level("l2") < 0.6 {
		t.Fatalf("after hold: l1 %.2f l2 %.2f", level("l1"), level("l2"))
	}
	// A second person under l3: both l2 and l3 lit.
	for i := 0; i < 3; i++ {
		f++
		r.frame(f, track.Result{Tracks: []track.Track{
			walker(t, 1, 0, stand, 0, 0), walker(t, 2, 0, geom.Point{X: 5, Y: 6}, 0, 0),
		}})
	}
	if level("l3") < 0.95 || level("l2") < 0.6 {
		t.Fatalf("two people: l2 %.2f l3 %.2f", level("l2"), level("l3"))
	}
}

func TestKeepAndConfigErrors(t *testing.T) {
	t.Parallel()
	s, err := New(Config{
		Labels:   []string{"person", "cat"},
		MinScore: map[string]float32{"cat": 0.5},
		Ignore:   []geom.Polygon{{{X: 0, Y: 0}, {X: 0.2, Y: 0}, {X: 0.2, Y: 0.2}, {X: 0, Y: 0.2}}},
	})
	if err != nil {
		t.Fatal(err)
	}
	det := func(label string, score float32, x, y float32) detect.Det {
		return detect.Det{Label: label, Score: score, X1: x - 0.05, X2: x + 0.05, Y1: y - 0.1, Y2: y}
	}
	if !s.Keep(det("person", 0.3, 0.5, 0.5)) || s.Keep(det("car", 0.9, 0.5, 0.5)) ||
		s.Keep(det("cat", 0.4, 0.5, 0.5)) || s.Keep(det("person", 0.9, 0.1, 0.1)) {
		t.Fatal("Keep")
	}
	bad := []Config{
		{Labels: []string{"unicorn"}},
		{Zones: []ZoneConfig{{Name: "z", Polygon: geom.Polygon{{X: 0, Y: 0}, {X: 1, Y: 0}}}}},
		{Zones: []ZoneConfig{street, street}},
		{Points: []PointConfig{{Name: "p", At: &geom.Point{X: 0.5, Y: 0.5}}}},                                                          // no radius
		{Points: []PointConfig{{Name: "p", Ground: &geom.Point{X: 1, Y: 1}, Radius: 1}}},                                               // ground without calibration
		{Points: []PointConfig{{Name: "p", Radius: 1}}},                                                                                // neither at nor ground
		{Ground: append(append([]GroundRef{}, lawn...), GroundRef{Image: geom.Point{X: 0.5, Y: 0.6}, Ground: geom.Point{X: 9, Y: 2}})}, // a fifth point that disagrees
		{Motion: Motion{StillSpeed: 1, MoveSpeed: 0.5}},
	}
	for i, c := range bad {
		if _, err := New(c); err == nil {
			t.Errorf("bad config %d accepted", i)
		}
	}
}

func TestStrings(t *testing.T) {
	t.Parallel()
	g := geom.Point{X: 1.5, Y: 2}
	e := Event{Type: EventZoneStationary, Zone: "street", ID: 9, Label: "car", X: 0.18, Y: 0.59,
		Ground: &g, StillFor: 30, Arrived: true, Occluded: true}
	want := "zone.stationary street #9 car (0.180,0.590) ground (1.50,2.00) m still 30s arrived occluded"
	if got := e.String(); got != want {
		t.Fatalf("got %q\nwant %q", got, want)
	}
	eta := 1.25
	if got := (PointState{Point: "l1", Level: 0.8, ID: 3, ETA: &eta}).String(); got != "point l1 0.80 #3 eta 1.2s" {
		t.Fatal(got)
	}
	if got := (ZoneState{Zone: "street", Counts: map[string]int{"car": 2}}).String(); got != "zone street map[car:2]" {
		t.Fatal(got)
	}
}

// A pool on the lawn, guarded for everyone: warning within 1.5 m.
func poolGuard() Config {
	return Config{Cam: "yard", Ground: lawn, Zones: []ZoneConfig{{
		Name:   "pool",
		Ground: geom.Polygon{{X: 1, Y: 5}, {X: 3, Y: 5}, {X: 3, Y: 8}, {X: 1, Y: 8}},
		Labels: []string{"person"},
		Guard:  &GuardConfig{Who: "any", Warning: &GuardLevel{Within: 1.5}, Hold: 10 * time.Second},
	}}}
}

// A person's track breaks next to the pool (the tracker lost them) and a new one starts a
// moment later, a few centimetres away: the new track continues the person and takes their
// alert; the old one doesn't report "lost" or "none".
func TestGuardContinuesBrokenTrack(t *testing.T) {
	t.Parallel()
	r := newRecorder(t, poolGuard())
	stand := geom.Point{X: 2, Y: 4} // 1 m from the pool
	f := 0
	for ; f < 10; f++ {
		r.frame(f, track.Result{Tracks: []track.Track{walker(t, 1, 0, stand, 0, 0)}})
	}
	if got := r.find(EventZoneApproach, 1); len(got) != 1 || got[0].Level != "warning" {
		t.Fatalf("approach events %v", got)
	}
	old := walker(t, 1, 0, stand, 0, 0)
	old.Last = at(f - 1)
	r.frame(f, track.Result{Ended: []track.Track{old}})
	f += 3
	for end := f + 10; f < end; f++ {
		r.frame(f, track.Result{Tracks: []track.Track{walker(t, 2, 0, geom.Point{X: 2.2, Y: 4}, 0, 0)}})
	}
	starts := r.find(EventObjectStart, 2)
	if len(starts) != 1 || starts[0].Continues != 1 {
		t.Fatalf("start of #2 %+v, want continues #1", starts)
	}
	if got := r.find(EventZoneApproach, 1); len(got) != 1 {
		t.Fatalf("#1 reported again after it was continued: %v", got)
	}
	if got := r.find(EventZoneApproach, 2); len(got) != 0 {
		t.Fatalf("#2 re-raised an alert it took over: %v", got)
	}
	if o := r.last.Objects[0]; o.ID != 2 || o.Continues != 1 {
		t.Fatalf("object %+v", o)
	}
	// Far away or long after, no continuation.
	gone := walker(t, 2, 0, geom.Point{X: 2.2, Y: 4}, 0, 0)
	gone.Last = at(f - 1)
	r.frame(f, track.Result{Ended: []track.Track{gone}})
	f += 40 // 8 s
	r.frame(f, track.Result{Tracks: []track.Track{walker(t, 3, 0, geom.Point{X: 2.2, Y: 4}, 0, 0)}})
	r.frame(f+1, track.Result{Tracks: []track.Track{walker(t, 3, 0, geom.Point{X: 2.2, Y: 4}, 0, 0), walker(t, 4, 0, geom.Point{X: 5.5, Y: 1}, 0, 0)}})
	for _, id := range []int{3, 4} {
		if s := r.find(EventObjectStart, id); len(s) != 1 || s[0].Continues != 0 {
			t.Fatalf("#%d start %+v, want no continuation", id, s)
		}
	}
}

// A guard on an image zone that reaches the horizon couldn't be measured on the ground and
// would never alarm: refused.
func TestGuardNeedsGround(t *testing.T) {
	t.Parallel()
	cfg := poolGuard()
	cfg.Zones[0].Ground = nil
	// The lawn's horizon is above the image (y ≈ −0.6): reach past it.
	cfg.Zones[0].Polygon = geom.Polygon{{X: 0.2, Y: 0.9}, {X: 0.8, Y: 0.9}, {X: 0.8, Y: -0.8}, {X: 0.2, Y: -0.8}}
	if _, err := New(cfg); err == nil {
		t.Fatal("a guarded zone above the horizon accepted")
	}
	cfg.Zones[0].Polygon = geom.Polygon{{X: 0.2, Y: 0.9}, {X: 0.8, Y: 0.9}, {X: 0.7, Y: 0.6}, {X: 0.3, Y: 0.6}}
	if _, err := New(cfg); err != nil {
		t.Fatalf("a guarded zone on the lawn: %v", err)
	}
}

// The tracker found a person's old track again after a new one had continued it: the old
// one raises alerts again (it isn't left out as "continued").
func TestGuardContinuedTrackComesBack(t *testing.T) {
	t.Parallel()
	r := newRecorder(t, poolGuard())
	far, near := geom.Point{X: 5.5, Y: 1}, geom.Point{X: 2, Y: 4}
	f := 0
	for ; f < 5; f++ {
		r.frame(f, track.Result{Tracks: []track.Track{walker(t, 1, 0, far, 0, 0)}})
	}
	lost := walker(t, 1, 0, far, 0, 0)
	lost.State, lost.Last = track.StateLost, at(f-1)
	r.frame(f, track.Result{Tracks: []track.Track{lost, walker(t, 2, 0, geom.Point{X: 5.6, Y: 1}, 0, 0)}})
	if s := r.find(EventObjectStart, 2); len(s) != 1 || s[0].Continues != 1 {
		t.Fatalf("#2 start %+v", s)
	}
	f++
	// #1 is found again and walks to the pool; #2 is gone.
	r.frame(f, track.Result{Tracks: []track.Track{walker(t, 1, 0, far, 0, 0)}, Ended: []track.Track{walker(t, 2, 0, geom.Point{X: 5.6, Y: 1}, 0, 0)}})
	for f++; f < 15; f++ {
		r.frame(f, track.Result{Tracks: []track.Track{walker(t, 1, 0, near, 0, 0)}})
	}
	if got := r.find(EventZoneApproach, 1); len(got) == 0 || got[len(got)-1].Level != "warning" {
		t.Fatalf("#1 next to the pool: approach events %v, want a warning", got)
	}
}

// A person's box cut by the frame (head above it, feet below it) isn't measured: an adult
// walking under the camera would read as a child.
func TestHeightSkipsCutBoxes(t *testing.T) {
	t.Parallel()
	s, err := New(Config{Cam: "yard", Ground: lawn, Verticals: []geom.VerticalRef{
		{Bottom: geom.Point{X: 0.21, Y: 0.43}, Top: geom.Point{X: 0.20, Y: 0.28}, Height: 2.5},
		{Bottom: geom.Point{X: 0.78, Y: 0.42}, Top: geom.Point{X: 0.79, Y: 0.28}, Height: 2.3},
	}})
	if err != nil {
		t.Fatal(err)
	}
	whole := detect.Det{X1: 0.45, X2: 0.55, Y1: 0.30, Y2: 0.80}
	if h := s.height(whole); h <= 0 {
		t.Fatalf("whole box: height %v", h)
	}
	for name, b := range map[string]detect.Det{
		"head cut": {X1: 0.45, X2: 0.55, Y1: 0, Y2: 0.80},
		"feet cut": {X1: 0.45, X2: 0.55, Y1: 0.30, Y2: 1},
	} {
		if h := s.height(b); h != 0 {
			t.Errorf("%s: height %.2f, want none", name, h)
		}
	}
}

// A light over a stretch of the lawn: x 1–3, y 5–8 (metres), fading over 1.5 m.
func areaLight(moved bool) Config {
	return Config{Cam: "yard", Ground: lawn, Points: []PointConfig{{
		Name: "pool", Area: geom.Polygon{{X: 1, Y: 5}, {X: 3, Y: 5}, {X: 3, Y: 8}, {X: 1, Y: 8}},
		Lead: time.Second, Hold: 2 * time.Second, Moved: moved,
	}}}
}

func lastPoint(r *recorder, name string) PointState {
	ps := r.points[name]
	return ps[len(ps)-1]
}

// Inside the area the level is 1 wherever you are (a person on the far side of a pool
// lights it fully); just outside it fades; walking towards it, it rises before you get
// there, with an ETA.
func TestAreaPointLevels(t *testing.T) {
	t.Parallel()
	for _, tc := range []struct {
		name   string
		at     geom.Point
		lo, hi float64
	}{
		{"inside, middle", geom.Point{X: 2, Y: 6.5}, 1, 1},
		{"inside, at a corner", geom.Point{X: 2.95, Y: 7.95}, 1, 1},
		{"1 m outside", geom.Point{X: 4, Y: 6.5}, 0.2, 0.32},
		{"2 m outside", geom.Point{X: 5, Y: 6.5}, 0, 0},
	} {
		r := newRecorder(t, areaLight(false))
		for f := range 5 {
			r.frame(f, track.Result{Tracks: []track.Track{walker(t, 1, 0, tc.at, 0, 0)}})
		}
		if l := lastPoint(r, "pool").Level; l < tc.lo || l > tc.hi {
			t.Errorf("%s: level %.2f, want %.2f–%.2f", tc.name, l, tc.lo, tc.hi)
		}
	}

	// Walking up the lawn at 1.4 m/s from y = 1 towards the area (which starts at y = 5).
	r := newRecorder(t, areaLight(false))
	risen, entered := -1, -1
	for f := range 25 {
		r.frame(f, track.Result{Tracks: []track.Track{walker(t, 1, f, geom.Point{X: 2, Y: 1}, 0, 1.4)}})
		y := 1 + 1.4*float64(f)/fps
		if p := lastPoint(r, "pool"); risen < 0 && p.Level >= 0.5 {
			risen = f
			if p.ETA == nil || *p.ETA <= 0 {
				t.Errorf("rising before arriving without an ETA: %+v", p)
			}
		}
		if entered < 0 && y >= 5 {
			entered = f
		}
	}
	if risen < 0 || entered-risen < 5 { // 1 s at 5 fps
		t.Fatalf("level 0.5 at frame %d, area entered at frame %d: want a second ahead at least", risen, entered)
	}
}

// moved: someone standing still since they appeared (or a coat the detector takes for a
// person) lights nothing; once they move, they do.
func TestAreaPointMovedOnly(t *testing.T) {
	t.Parallel()
	still := geom.Point{X: 2, Y: 6}
	for _, moved := range []bool{false, true} {
		r := newRecorder(t, areaLight(moved))
		for f := range 20 {
			r.frame(f, track.Result{Tracks: []track.Track{walker(t, 1, 0, still, 0, 0)}})
		}
		want := 1.0
		if moved {
			want = 0
		}
		if l := lastPoint(r, "pool").Level; l != want {
			t.Errorf("moved %v: a person who never moved: level %.2f, want %.0f", moved, l, want)
		}
	}
	// A person who walks in and stops counts, standing or not.
	r := newRecorder(t, areaLight(true))
	f := 0
	for ; f < 15; f++ { // walks from y = 3 to y = 6.15
		r.frame(f, track.Result{Tracks: []track.Track{walker(t, 1, f, geom.Point{X: 2, Y: 3}, 0, 1.05)}})
	}
	stop := walker(t, 1, f, geom.Point{X: 2, Y: 3}, 0, 1.05)
	stop.VX, stop.VY = 0, 0
	for end := f + 50; f < end; f++ { // then stands there 10 s
		r.frame(f, track.Result{Tracks: []track.Track{stop}})
	}
	if l := lastPoint(r, "pool").Level; l != 1 {
		t.Fatalf("walked in and stopped: level %.2f, want 1", l)
	}
}

func TestAreaPointConfigErrors(t *testing.T) {
	t.Parallel()
	area := geom.Polygon{{X: 1, Y: 5}, {X: 3, Y: 5}, {X: 3, Y: 8}}
	for name, pc := range map[string]PointConfig{
		"area and ground":  {Name: "p", Area: area, Ground: &geom.Point{X: 1, Y: 1}},
		"area with radius": {Name: "p", Area: area, Radius: 2},
		"two points":       {Name: "p", Area: geom.Polygon{{X: 1, Y: 5}, {X: 3, Y: 5}}},
	} {
		if _, err := New(Config{Cam: "yard", Ground: lawn, Points: []PointConfig{pc}}); err == nil {
			t.Errorf("%s: accepted", name)
		}
	}
	if _, err := New(Config{Cam: "yard", Points: []PointConfig{{Name: "p", Area: area}}}); err == nil {
		t.Error("an area without calibration accepted")
	}
}
