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
	"github.com/eduardpaul/goculus/internal/track"
)

// Scene follows one camera. It is not safe for concurrent use: feed it the camera's
// tracker results in order, from one goroutine.
type Scene struct {
	cfg      Config
	labels   map[string]bool
	ground   *geom.Homography
	objects  map[int]*object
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
	if len(cfg.Ground) > 0 {
		src := make([]geom.Point, len(cfg.Ground))
		dst := make([]geom.Point, len(cfg.Ground))
		for i, g := range cfg.Ground {
			src[i], dst[i] = g.Image, g.Ground
		}
		h, rms, err := geom.FitHomography(src, dst)
		if err != nil {
			return nil, fmt.Errorf("scene %s: ground: %w", cfg.Cam, err)
		}
		if rms > maxGroundRMS {
			return nil, fmt.Errorf("scene %s: ground points disagree by %.2f m (rms): check them", cfg.Cam, rms)
		}
		s.ground = &h
	}
	for _, zc := range cfg.Zones {
		s.zones = append(s.zones, &zone{cfg: zc, labels: labelSet(zc.Labels)})
	}
	for _, pc := range cfg.Points {
		p := &point{cfg: pc, labels: labelSet(pc.Labels)}
		switch {
		case pc.Ground != nil:
			p.at = *pc.Ground
		case s.ground != nil:
			g, ok := s.ground.Apply(*pc.At)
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
		o.groundPos, o.onGround = s.ground.Apply(o.pos)
	}
	o.speed = s.speedOf(tk, o.pos)
	return o, !ok
}

// speedOf is the speed of the object's foot: m/s on the ground when calibrated, else box
// heights per second.
func (s *Scene) speedOf(tk track.Track, foot geom.Point) float64 {
	vx, vy := float64(tk.VX), float64(tk.VY)
	if s.ground != nil {
		const dt = 0.2 // a short step, so the homography is close to linear over it
		g0, ok0 := s.ground.Apply(foot)
		g1, ok1 := s.ground.Apply(geom.Point{X: foot.X + vx*dt, Y: foot.Y + vy*dt})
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
			if z.cfg.Polygon.Contains(o.pos) {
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
		changed := math.Abs(p.level-p.published) >= p.cfg.Step || (p.level == 0) != (p.published == 0)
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
		if o.track.State != track.StateTracked || !p.accepts(o.label) {
			continue
		}
		now, ok1 := s.place(o.pos)
		pred, ok2 := s.place(geom.Point{X: o.pos.X + float64(o.track.VX)*lead, Y: o.pos.Y + float64(o.track.VY)*lead})
		if !ok1 || !ok2 {
			continue
		}
		dNow, dPred := geom.Dist(now, p.at), geom.Dist(pred, p.at)
		lvl := falloff(min(dNow, dPred) / p.cfg.Radius)
		if lvl <= best {
			continue
		}
		best, id, eta = lvl, o.id, nil
		switch approach := (dNow - dPred) / lead; {
		case dNow <= 0.15*p.cfg.Radius:
			eta = ptr(0.0)
		case approach > 0:
			eta = ptr(round2(dNow / approach))
		}
	}
	return best, id, eta
}

// place maps an image point to where distances are measured: the ground, or image
// heights.
func (s *Scene) place(p geom.Point) (geom.Point, bool) {
	if s.ground != nil {
		return s.ground.Apply(p)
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
		Occluded: o.track.Occluded, Since: o.first,
	}
	if o.onGround {
		v.Ground = &geom.Point{X: round2(o.groundPos.X), Y: round2(o.groundPos.Y)}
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
