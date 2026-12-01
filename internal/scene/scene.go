// Package scene turns one camera's tracks into meaning: where each object stands (image
// and, with calibration, ground), whether it moves or is parked, which zones it is in,
// how close it is to named points, and the events when any of that changes.
//
// It knows nothing about decisions: "someone parked while we're away" or "light lamp 2"
// is up to whoever reads the events and states (Node‑RED). See docs/main.md, Scene.
package scene

import (
	"cmp"
	"fmt"
	"math"
	"slices"
	"time"

	"github.com/eduardpaul/goculus/internal/detect"
	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/person"
	"github.com/eduardpaul/goculus/internal/track"
)

// Scene follows one camera. It is not safe for concurrent use: feed it the camera's
// tracker results in order, from one goroutine.
type Scene struct {
	cfg      Config
	labels   map[string]bool
	ground   *geom.Homography
	front    float64         // the sign of ground.Side on the calibration marks (this side of the horizon)
	metro    *geom.Metrology // heights (ground + verticals)
	lens     *geom.Lens      // nil: none
	lensFit  geom.LensFit
	objects  map[int]*object
	gone     []gone // people whose tracks ended recently (continuation)
	zones    []*zone
	points   []*point
	occupied bool // occupancy published at least once
}

// New builds a scene; it fits the ground calibration if there is one.
func New(cfg Config) (*Scene, error) {
	cfg, err := cfg.withDefaults()
	if err != nil {
		return nil, fmt.Errorf("scene %s: %w", cfg.Cam, err)
	}
	s := &Scene{cfg: cfg, labels: labelSet(cfg.Labels), objects: map[int]*object{}}
	if s.lens, s.lensFit, err = cfg.Lens.Build(cfg.Aspect); err != nil {
		return nil, fmt.Errorf("scene %s: lens: %w", cfg.Cam, err)
	}
	if len(cfg.Ground) > 0 {
		src := make([]geom.Point, len(cfg.Ground))
		dst := make([]geom.Point, len(cfg.Ground))
		for i, g := range cfg.Ground {
			src[i], dst[i] = s.lens.Undistort(g.Image), g.Ground
		}
		h, rms, err := geom.FitHomography(src, dst)
		if err != nil {
			return nil, fmt.Errorf("scene %s: ground: %w", cfg.Cam, err)
		}
		if rms > maxGroundRMS {
			return nil, fmt.Errorf("scene %s: ground points disagree by %.2f m (rms): check them", cfg.Cam, rms)
		}
		s.ground = &h
		s.front = math.Copysign(1, h.Side(src[0]))
		if len(cfg.Verticals) > 0 {
			refs := make([]geom.VerticalRef, len(cfg.Verticals))
			for i, v := range cfg.Verticals {
				refs[i] = geom.VerticalRef{Bottom: s.lens.Undistort(v.Bottom), Top: s.lens.Undistort(v.Top), Height: v.Height}
			}
			m, back, err := geom.NewMetrology(h, cfg.Aspect, refs)
			if err != nil {
				return nil, fmt.Errorf("scene %s: verticals: %w", cfg.Cam, err)
			}
			for i, b := range back {
				if math.Abs(b-cfg.Verticals[i].Height) > maxVerticalError {
					return nil, fmt.Errorf("scene %s: vertical %d measures %.2f m but is %.2f m: check it",
						cfg.Cam, i+1, b, cfg.Verticals[i].Height)
				}
			}
			s.metro = m
		}
	}
	for _, zc := range cfg.Zones {
		z := &zone{cfg: zc, labels: labelSet(zc.Labels), ground: zc.Ground}
		if z.ground == nil && s.ground != nil { // an image polygon maps exactly (lines stay lines)
			for _, p := range zc.Polygon {
				g, ok := s.toGround(p)
				if !ok {
					z.ground = nil
					break
				}
				z.ground = append(z.ground, g)
			}
		}
		if zc.Guard != nil && z.ground == nil { // a guard without ground would never alarm
			return nil, fmt.Errorf("scene: zone %s: the guard needs the zone on the ground, and its polygon reaches the horizon: draw it lower, or give ground coordinates", zc.Name)
		}
		s.zones = append(s.zones, z)
	}
	for _, pc := range cfg.Points {
		p := &point{cfg: pc, labels: labelSet(pc.Labels), area: pc.Area}
		switch {
		case pc.Area != nil:
		case pc.Ground != nil:
			p.at = *pc.Ground
		case s.ground != nil:
			g, ok := s.toGround(*pc.At)
			if !ok {
				return nil, fmt.Errorf("scene %s: point %s is on the horizon", cfg.Cam, pc.Name)
			}
			p.at = g
		default:
			p.at = s.imageUnits(*pc.At)
		}
		s.points = append(s.points, p)
	}
	return s, nil
}

// Calibrated tells whether positions and speeds are on the ground, in metres.
func (s *Scene) Calibrated() bool { return s.ground != nil }

// Keep tells whether a detection (camera coordinates) belongs in this scene: its label
// is followed, its score is high enough for that label, and its foot is not in an
// ignored area. Apply it before the tracker.
func (s *Scene) Keep(d detect.Det) bool {
	if s.labels != nil && !s.labels[d.Label] {
		return false
	}
	if min, ok := s.cfg.MinScore[d.Label]; ok && d.Score < min {
		return false
	}
	fx, fy := d.Foot()
	foot := geom.Point{X: float64(fx), Y: float64(fy)}
	for _, pg := range s.cfg.Ignore {
		if pg.Contains(foot) {
			return false
		}
	}
	return true
}

// Update takes the tracker's result for the frame at ts.
func (s *Scene) Update(ts time.Time, res track.Result) Output {
	var out Output
	seen := make(map[int]bool, len(res.Tracks))
	for _, tk := range res.Tracks {
		seen[tk.ID] = true
		o, isNew := s.object(tk)
		if isNew {
			out.Events = append(out.Events, s.event(EventObjectStart, ts, o))
		}
		s.motion(&out, ts, o)
		s.inZones(&out, ts, o)
	}
	for _, tk := range res.Ended {
		if o := s.objects[tk.ID]; o != nil {
			o.track = tk
			s.end(&out, ts, o)
		}
	}
	for id, o := range s.objects { // dropped by the tracker without an end (duplicates)
		if !seen[id] {
			s.end(&out, ts, o)
		}
	}
	s.guards(&out, ts)
	s.occupancy(&out)
	s.levels(&out, ts)
	out.Objects = s.snapshot()
	return out
}

// object returns the state of the track's object, creating it for a new track.
func (s *Scene) object(tk track.Track) (*object, bool) {
	o, ok := s.objects[tk.ID]
	if !ok {
		o = &object{id: tk.ID, label: tk.Label, first: tk.First, zones: map[string]*membership{}}
		s.objects[tk.ID] = o
	}
	o.track = tk
	fx, fy := tk.Box.Foot()
	o.pos = geom.Point{X: float64(fx), Y: float64(fy)}
	o.groundPos, o.onGround = geom.Point{}, false
	if s.ground != nil {
		o.groundPos, o.onGround = s.toGround(o.pos)
	}
	if !ok && tk.Label == "person" {
		s.continueFrom(o, tk.Last)
	}
	if o.succeeded && tk.State == track.StateTracked {
		// The tracker found the old track again: it is the person (again). Its guard
		// alerts went to the successor; it raises its own from now on.
		o.succeeded = false
	}
	o.speed = s.speedOf(tk, o.pos)
	if tk.Label == "person" && tk.State == track.StateTracked { // keypoints if any, else the box
		if o.person == nil {
			o.person = &person.Tracker{}
		}
		height := s.height(tk.Box)
		d := tk.Box
		d.Keypoints = tk.Keypoints
		o.person.Add(person.Observe(d, s.cfg.Aspect, height))
	}
	return o, !ok
}

// speedOf is the speed of the object's foot: m/s on the ground when calibrated, else box
// heights per second.
func (s *Scene) speedOf(tk track.Track, foot geom.Point) float64 {
	vx, vy := float64(tk.VX), float64(tk.VY)
	if s.ground != nil {
		const dt = 0.2 // a short step, so the homography is close to linear over it
		g0, ok0 := s.toGround(foot)
		g1, ok1 := s.toGround(geom.Point{X: foot.X + vx*dt, Y: foot.Y + vy*dt})
		if !ok0 || !ok1 {
			return 0
		}
		return geom.Dist(g0, g1) / dt
	}
	h := float64(tk.Box.Y2 - tk.Box.Y1)
	if h <= 0 {
		return 0
	}
	return math.Hypot(vx*s.cfg.Aspect, vy) / h
}

// imageUnits maps an image point to units where x and y are both image heights.
func (s *Scene) imageUnits(p geom.Point) geom.Point {
	return geom.Point{X: p.X * s.cfg.Aspect, Y: p.Y}
}

// motion updates moving/stationary and arrived from the object's speed (tracked frames
// only: a lost track's velocity is a guess).
func (s *Scene) motion(out *Output, ts time.Time, o *object) {
	if o.track.State != track.StateTracked {
		return
	}
	m := s.cfg.Motion
	switch {
	case o.speed > m.MoveSpeed:
		o.stillSince = time.Time{}
		if o.fastFrames++; o.fastFrames >= moveFrames && o.state != StateMoving {
			wasStill := o.state == StateStationary
			o.state, o.arrived = StateMoving, true
			for _, zm := range o.zones {
				zm.stationaryFired = false // it can park again
			}
			if wasStill {
				out.Events = append(out.Events, s.event(EventObjectMoving, ts, o))
			}
		}
	case o.speed < m.StillSpeed:
		o.fastFrames = 0
		if o.stillSince.IsZero() {
			o.stillSince = ts
		}
		if o.state != StateStationary && ts.Sub(o.stillSince) >= m.Still {
			o.state = StateStationary
			out.Events = append(out.Events, s.event(EventObjectStationary, ts, o))
		}
	default: // between the two speeds: the state holds, but stillness is broken
		o.fastFrames = 0
		o.stillSince = time.Time{}
	}
}

// inZones updates the object's zone memberships.
func (s *Scene) inZones(out *Output, ts time.Time, o *object) {
	for _, z := range s.zones {
		if !z.accepts(o.label) || (s.labels != nil && !s.labels[o.label]) {
			continue
		}
		m := o.zones[z.cfg.Name]
		if m == nil {
			m = &membership{}
			o.zones[z.cfg.Name] = m
		}
		if o.track.State == track.StateTracked {
			inside := false
			switch {
			case z.cfg.Polygon != nil:
				inside = z.cfg.Polygon.Contains(o.pos)
			case o.onGround:
				inside = z.ground.Contains(o.groundPos)
			}
			if inside {
				m.insideFrames++
				m.lastInside = ts
			} else {
				m.insideFrames = 0
			}
			if !m.in && m.insideFrames >= z.cfg.Inertia {
				m.in, m.enteredAt = true, ts
				if !slices.Contains(o.visited, z.cfg.Name) {
					o.visited = append(o.visited, z.cfg.Name)
				}
				e := s.event(EventZoneEnter, ts, o)
				e.Zone = z.cfg.Name
				out.Events = append(out.Events, e)
			}
		}
		if !m.in {
			continue
		}
		if ts.Sub(m.lastInside) >= z.cfg.Leave {
			s.leave(out, ts, o, z.cfg.Name, m)
			continue
		}
		if z.cfg.Stationary > 0 && !m.stationaryFired && !o.stillSince.IsZero() {
			since := o.stillSince
			if m.enteredAt.After(since) {
				since = m.enteredAt
			}
			if stillFor := ts.Sub(since); stillFor >= z.cfg.Stationary {
				m.stationaryFired = true
				e := s.event(EventZoneStationary, ts, o)
				e.Zone, e.StillFor = z.cfg.Name, seconds(stillFor)
				out.Events = append(out.Events, e)
			}
		}
	}
}

func (s *Scene) leave(out *Output, ts time.Time, o *object, name string, m *membership) {
	e := s.event(EventZoneLeave, ts, o)
	e.Zone, e.Dwell = name, seconds(ts.Sub(m.enteredAt))
	out.Events = append(out.Events, e)
	*m = membership{}
}

// end closes the object's zones and reports its end.
func (s *Scene) end(out *Output, ts time.Time, o *object) {
	names := make([]string, 0, len(o.zones))
	for name, m := range o.zones {
		if m.in {
			names = append(names, name)
		}
	}
	slices.Sort(names)
	for _, name := range names {
		s.leave(out, ts, o, name, o.zones[name])
	}
	e := s.event(EventObjectEnd, ts, o)
	e.Duration = seconds(o.track.Last.Sub(o.first))
	e.Zones = o.visited
	out.Events = append(out.Events, e)
	delete(s.objects, o.id)
	if o.label == "person" && !o.succeeded {
		s.gone = append(s.gone, gone{o: o, end: o.track.Last})
	}
}

// A track breaks when the tracker can't follow a person (someone stands up and walks off
// in one frame, two people cross, the detector misses a few frames). A new person track
// that starts where a person was lost or ended moments ago continues that person: it takes
// their child/adult evidence and their guard alerts, so a child doesn't become "undecided"
// (or an adult a child) and an alert doesn't restart, every time the track breaks.
const (
	continueWithin = 5 * time.Second // since the person was last seen
	continueRadius = 1.5             // metres on the ground (calibrated cameras)
	continueImage  = 1.0             // else box heights in the image
)

// continueFrom makes the new person o, first seen at now, continue the nearest person lost
// or gone within continueWithin and continueRadius, if any.
func (s *Scene) continueFrom(o *object, now time.Time) {
	kept := s.gone[:0]
	for _, g := range s.gone {
		if now.Sub(g.end) <= continueWithin {
			kept = append(kept, g)
		}
	}
	s.gone = kept
	var best *object
	bestD := math.Inf(1)
	try := func(c *object, last time.Time) {
		if c == o || c.succeeded || now.Sub(last) > continueWithin {
			return
		}
		if d, ok := s.continueDist(o, c); ok && d < bestD {
			best, bestD = c, d
		}
	}
	for _, c := range s.objects {
		if c.label == "person" && c.track.State == track.StateLost {
			try(c, c.track.Last)
		}
	}
	for _, g := range s.gone {
		try(g.o, g.end)
	}
	if best == nil {
		return
	}
	best.succeeded = true
	o.continues = best.id
	o.arrived = best.arrived
	if best.person != nil {
		o.person = best.person.Clone()
	}
	for _, z := range s.zones {
		if gt := z.guards[best.id]; gt != nil {
			delete(z.guards, best.id)
			gt.ended = false
			z.guards[o.id] = gt
		}
	}
}

// continueDist is how far c was last seen from where o starts: metres on the ground when
// both are on it, else image distance in c's box heights. ok is false beyond the limit.
func (s *Scene) continueDist(o, c *object) (float64, bool) {
	if o.onGround && c.onGround {
		d := geom.Dist(o.groundPos, c.groundPos)
		return d, d <= continueRadius
	}
	h := float64(c.track.Box.Y2 - c.track.Box.Y1)
	if h <= 0 {
		return 0, false
	}
	a, b := s.imageUnits(o.pos), s.imageUnits(c.pos)
	d := math.Hypot(a.X-b.X, a.Y-b.Y) / h
	return d, d <= continueImage
}

// occupancy reports zones whose counts changed (all of them the first time).
func (s *Scene) occupancy(out *Output) {
	for _, z := range s.zones {
		counts := map[string]int{}
		for _, o := range s.objects {
			if m := o.zones[z.cfg.Name]; m != nil && m.in {
				counts[o.label]++
			}
		}
		if !s.occupied || !mapsEqual(counts, z.counts) {
			z.counts = counts
			out.Zones = append(out.Zones, ZoneState{Zone: z.cfg.Name, Counts: counts})
		}
	}
	s.occupied = true
}

// levels computes each point's level and reports those that changed by a step.
func (s *Scene) levels(out *Output, ts time.Time) {
	for _, p := range s.points {
		best, id, eta := s.nearest(p)
		switch {
		case best >= p.level:
			p.level, p.heldUntil = best, ts.Add(p.cfg.Hold)
		case !ts.Before(p.heldUntil):
			p.level, p.heldUntil = best, ts.Add(p.cfg.Hold)
		}
		if best > 0 {
			p.id, p.eta = id, eta
		}
		// Reaching 0 or 1 is always published, however small the step: a light at 0.91 when
		// it should be full, or just above 0 when it should be off, would stay so.
		changed := math.Abs(p.level-p.published) >= p.cfg.Step ||
			(p.level == 0) != (p.published == 0) || (p.level == 1) != (p.published == 1)
		if !p.reported || changed {
			p.reported, p.published = true, p.level
			ps := PointState{Point: p.cfg.Name, Level: round2(p.level)}
			if p.level > 0 {
				ps.ID, ps.ETA = p.id, p.eta
			}
			out.Points = append(out.Points, ps)
		}
	}
}

// nearest finds the object that brings p's level highest: its level, id, and ETA.
func (s *Scene) nearest(p *point) (best float64, id int, eta *float64) {
	lead := p.cfg.Lead.Seconds()
	for _, o := range s.objects {
		if o.track.State != track.StateTracked || !p.accepts(o.label) || (p.cfg.Moved && !o.arrived) {
			continue
		}
		now, ok1 := s.place(o.pos)
		pred, ok2 := s.place(geom.Point{X: o.pos.X + float64(o.track.VX)*lead, Y: o.pos.Y + float64(o.track.VY)*lead})
		if !ok1 || !ok2 {
			continue
		}
		var dNow, dPred, span float64
		if p.area != nil { // distance to the area: 0 inside
			dNow, dPred, span = p.area.Distance(now), p.area.Distance(pred), p.cfg.Fade
		} else {
			dNow, dPred, span = geom.Dist(now, p.at), geom.Dist(pred, p.at), p.cfg.Radius
		}
		lvl := falloff(min(dNow, dPred) / span)
		if lvl <= best {
			continue
		}
		best, id, eta = lvl, o.id, nil
		switch approach := (dNow - dPred) / lead; {
		case p.area != nil && dNow == 0:
			eta = ptr(0.0)
		case p.area == nil && dNow <= 0.15*p.cfg.Radius:
			eta = ptr(0.0)
		case approach > 0:
			eta = ptr(round2(dNow / approach))
		}
	}
	return best, id, eta
}

// toGround maps an image point to the ground; false at or beyond the horizon (there the
// homography mirrors points to places that aren't real) or without calibration.
func (s *Scene) toGround(p geom.Point) (geom.Point, bool) {
	if s.ground == nil {
		return geom.Point{}, false
	}
	p = s.lens.Undistort(p)
	if s.ground.Side(p)*s.front <= 0 {
		return geom.Point{}, false
	}
	return s.ground.Apply(p)
}

// Lens is the camera's lens (nil: none) and, when fitted from lines, how straight they came
// out (for calibrate).
func (s *Scene) Lens() (*geom.Lens, geom.LensFit) { return s.lens, s.lensFit }

// edgeMargin is how close to the image's top or bottom edge a box may reach and still be
// measured: closer, the box is probably cut (a head above the frame, feet below it).
const edgeMargin = 0.01

// height is the standing height of a person's box, measured up the true vertical from the
// feet to the box's top row; 0 without height calibration, or when the box touches the top
// or bottom edge: cut by the frame, it would measure an adult walking under the camera as
// a child.
func (s *Scene) height(b detect.Det) float64 {
	if s.metro == nil || b.Y1 <= edgeMargin || b.Y2 >= 1-edgeMargin {
		return 0
	}
	cx := float64(b.X1+b.X2) / 2
	foot := s.lens.Undistort(geom.Point{X: cx, Y: float64(b.Y2)})
	top := s.lens.Undistort(geom.Point{X: cx, Y: float64(b.Y1)})
	return s.metro.HeightToRow(foot, top.Y)
}

// place maps an image point to where distances are measured: the ground, or image
// heights.

func (s *Scene) place(p geom.Point) (geom.Point, bool) {
	if s.ground != nil {
		return s.toGround(p)
	}
	return s.imageUnits(p), true
}

// falloff is 1 at the point and 0 from the radius out, smoothly (1 − smoothstep).
func falloff(t float64) float64 {
	if t >= 1 {
		return 0
	}
	t = max(t, 0)
	return 1 - t*t*(3-2*t)
}

func (s *Scene) snapshot() []Object {
	objs := make([]Object, 0, len(s.objects))
	for _, o := range s.objects {
		objs = append(objs, s.view(o))
	}
	slices.SortFunc(objs, func(a, b Object) int { return cmp.Compare(a.ID, b.ID) })
	return objs
}

func (s *Scene) view(o *object) Object {
	v := Object{
		ID: o.id, Label: o.label, Score: o.track.Box.Score,
		X: round3(o.pos.X), Y: round3(o.pos.Y),
		VX: round3(float64(o.track.VX)), VY: round3(float64(o.track.VY)), Speed: round2(o.speed),
		State: o.state, Arrived: o.arrived, Lost: o.track.State == track.StateLost,
		Occluded: o.track.Occluded, Since: o.first, Continues: o.continues,
	}
	if o.onGround {
		v.Ground = &geom.Point{X: round2(o.groundPos.X), Y: round2(o.groundPos.Y)}
	}
	if o.person != nil {
		v.Child = ptr(round2(o.person.Score()))
		v.Class = string(o.person.Class())
		v.Posture = string(o.person.Posture())
		v.Height = round2(o.person.Height())
	}
	for name, m := range o.zones {
		if m.in {
			v.Zones = append(v.Zones, name)
		}
	}
	slices.Sort(v.Zones)
	return v
}

func (s *Scene) event(typ EventType, ts time.Time, o *object) Event {
	v := s.view(o)
	return Event{
		Type: typ, Cam: s.cfg.Cam, TS: ts, ID: o.id, Label: o.label, Score: v.Score,
		X: v.X, Y: v.Y, Ground: v.Ground, Speed: v.Speed, Arrived: o.arrived, Occluded: v.Occluded,
		Continues: o.continues, Child: v.Child, Class: v.Class, Posture: v.Posture, Height: v.Height,
	}
}

func mapsEqual(a, b map[string]int) bool {
	if len(a) != len(b) {
		return false
	}
	for k, v := range a {
		if b[k] != v {
			return false
		}
	}
	return true
}

func seconds(d time.Duration) float64 { return round2(d.Seconds()) }
func round2(v float64) float64        { return math.Round(v*100) / 100 }
func round3(v float64) float64        { return math.Round(v*1000) / 1000 }
func ptr[T any](v T) *T               { return &v }
