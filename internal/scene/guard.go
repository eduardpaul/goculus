package scene

import (
	"slices"
	"time"

	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/person"
	"github.com/eduardpaul/goculus/internal/track"
)

// Level is how severe an approach is.
type Level int

// Levels, mildest first.
const (
	LevelNone Level = iota
	LevelNotice
	LevelWarning
	LevelCritical
)

func (l Level) String() string {
	return [...]string{"none", "notice", "warning", "critical"}[l]
}

// MarshalText makes levels read as words in JSON.
func (l Level) MarshalText() ([]byte, error) { return []byte(l.String()), nil }

// guardTrack is one person's alert for one guarded zone.
type guardTrack struct {
	level     Level // after the hold
	shown     Level // last reported (after the adult-nearby cap)
	holdUntil time.Time
	dist      float64
	eta       *float64
	ended     bool   // the track is gone: the level holds, then clears
	last      Object // the person as last seen (for reports after the track ended)
	adult     bool   // an adult is near (with hysteresis)
}

// adultLeave is how much farther than AdultNearby an adult must step before the alert
// stops counting them as near: without it, an adult standing at the limit flips the level
// between critical and warning every frame.
const adultLeave = 0.5

// guardState is a zone's alert as published.
type guardState struct {
	level Level
	id    int
}

// guards updates every guarded zone's alerts after the objects moved.
func (s *Scene) guards(out *Output, ts time.Time) {
	for _, z := range s.zones {
		g := z.cfg.Guard
		if g == nil {
			continue
		}
		if z.guards == nil {
			z.guards = map[int]*guardTrack{}
		}
		for _, o := range s.objects {
			if !z.accepts(o.label) || o.label != "person" || o.succeeded {
				continue
			}
			gt := z.guards[o.id]
			if gt == nil {
				gt = &guardTrack{}
				z.guards[o.id] = gt
			}
			if o.track.State == track.StateTracked {
				raw := s.rawLevel(z, g, o, gt)
				switch {
				case g.Who == "child" && o.class() == person.Adult:
					// Settled as an adult: what was raised while undecided goes now, not
					// after the hold.
					gt.level, gt.holdUntil = LevelNone, ts
				case raw >= gt.level:
					gt.level, gt.holdUntil = raw, ts.Add(g.Hold)
				case !ts.Before(gt.holdUntil):
					gt.level, gt.holdUntil = raw, ts.Add(g.Hold)
				}
			} else if !ts.Before(gt.holdUntil) { // lost: the level holds, then clears
				gt.level = LevelNone
			}
			gt.last = s.view(o)
			s.report(out, ts, z, g, gt, o)
		}
		// Ended tracks keep their alert for what's left of the hold (counted from when the
		// person was last at that level), so a child who vanished at the edge (behind the
		// barbecue, into the water) isn't silently cleared, and one who walked away and
		// then out of view isn't held twice.
		for id, gt := range z.guards {
			if _, alive := s.objects[id]; alive {
				continue
			}
			gt.ended = true
			if !ts.Before(gt.holdUntil) {
				gt.level = LevelNone
			}
			s.report(out, ts, z, g, gt, nil)
			if gt.level == LevelNone {
				delete(z.guards, id)
			}
		}
		s.guardState(out, z)
	}
}

// rawLevel is the level a person's position and movement call for right now.
func (s *Scene) rawLevel(z *zone, g *GuardConfig, o *object, gt *guardTrack) Level {
	gt.dist, gt.eta = 0, nil
	if !o.onGround || z.ground == nil {
		return LevelNone
	}
	// Who is guarded: everyone, or children (and the undecided, when unsure means warn).
	if g.Who == "child" {
		switch o.class() {
		case person.Child:
		case person.Undecided:
			if !*g.UnknownAsChild {
				return LevelNone
			}
		default:
			return LevelNone
		}
	}
	dist := z.ground.Distance(o.groundPos)
	gt.dist = round2(dist)
	lead := g.Lead.Seconds()
	var eta float64 = -1
	if pred, ok := s.toGround(geom.Point{X: o.pos.X + float64(o.track.VX)*lead, Y: o.pos.Y + float64(o.track.VY)*lead}); ok && dist > 0 {
		if approach := (dist - z.ground.Distance(pred)) / lead; approach > 0.1 {
			eta = dist / approach
			gt.eta = ptr(round2(eta))
		}
	}
	level := LevelNone
	for l, th := range map[Level]*GuardLevel{LevelNotice: g.Notice, LevelWarning: g.Warning, LevelCritical: g.Critical} {
		if th == nil || l <= level {
			continue
		}
		if dist <= th.Within || (th.ETA > 0 && eta >= 0 && eta <= th.ETA.Seconds()) {
			level = l
		}
	}
	return level
}

// report emits zone.approach when what a person's alert shows changes.
func (s *Scene) report(out *Output, ts time.Time, z *zone, g *GuardConfig, gt *guardTrack, o *object) {
	shown := gt.level
	if o != nil && g.AdultNearby > 0 && o.onGround {
		d := g.AdultNearby
		if gt.adult {
			d += adultLeave
		}
		gt.adult = s.adultNear(o, d)
	} else if o != nil {
		gt.adult = false
	}
	adult := gt.adult
	if adult && shown == LevelCritical {
		shown = LevelWarning
	}
	if shown == gt.shown {
		return
	}
	gt.shown = shown
	v := gt.last
	e := Event{
		Type: EventZoneApproach, Cam: s.cfg.Cam, TS: ts, ID: v.ID, Label: v.Label, Score: v.Score,
		X: v.X, Y: v.Y, Ground: v.Ground, Speed: v.Speed, Arrived: v.Arrived, Occluded: v.Occluded,
		Zone: z.cfg.Name, Level: shown.String(), AdultNearby: adult, Lost: gt.ended || v.Lost,
		Continues: v.Continues, Child: v.Child, Class: v.Class, Posture: v.Posture, Height: v.Height,
	}
	if shown > LevelNone {
		e.Distance = ptr(gt.dist)
		e.ETA = gt.eta
	}
	out.Events = append(out.Events, e)
}

// adultNear tells whether a person classified as an adult stands within d metres of o.
// Adults the detector missed for a moment (lost, not ended) still count: they haven't
// left, and dropping them for a frame would flip the level.
func (s *Scene) adultNear(o *object, d float64) bool {
	for _, a := range s.objects {
		if a == o || a.label != "person" || !a.onGround || a.succeeded {
			continue
		}
		if a.class() == person.Adult && geom.Dist(a.groundPos, o.groundPos) <= d {
			return true
		}
	}
	return false
}

// guardState publishes the zone's alert (its most severe person) when it changes.
func (s *Scene) guardState(out *Output, z *zone) {
	best := guardState{}
	ids := make([]int, 0, len(z.guards))
	for id := range z.guards {
		ids = append(ids, id)
	}
	slices.Sort(ids)
	var top *guardTrack
	for _, id := range ids {
		if gt := z.guards[id]; gt.shown > best.level {
			best, top = guardState{level: gt.shown, id: id}, gt
		}
	}
	if z.guardReported && best == z.guardLast {
		return
	}
	z.guardReported, z.guardLast = true, best
	gs := GuardState{Zone: z.cfg.Name, Level: best.level.String()}
	if top != nil {
		gs.ID, gs.Distance, gs.ETA, gs.Child, gs.Lost = best.id, ptr(top.dist), top.eta, top.last.Child, top.ended
	}
	out.Guards = append(out.Guards, gs)
}
