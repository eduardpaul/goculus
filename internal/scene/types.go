package scene

import (
	"fmt"
	"strings"
	"time"

	"github.com/eduardpaul/goculus/internal/person"

	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/track"
)

// EventType names an event; the names are part of the MQTT/WebSocket API.
type EventType string

// The events a scene reports (see docs/main.md, Events and state).
const (
	EventObjectStart      EventType = "object.start"
	EventObjectStationary EventType = "object.stationary"
	EventObjectMoving     EventType = "object.moving"
	EventObjectEnd        EventType = "object.end"
	EventZoneEnter        EventType = "zone.enter"
	EventZoneLeave        EventType = "zone.leave"
	EventZoneStationary   EventType = "zone.stationary"
	EventZoneApproach     EventType = "zone.approach" // a guarded zone's alert level for a person changed
)

// ReasonNoFrames marks the events (object.end, zone.leave, …) of a camera that stopped
// sending frames: its objects ended because nobody can see them any more, not because
// they left (see pipeline.Config.NoFrames).
const ReasonNoFrames = "no_frames"

// MotionState is whether an object moves.
type MotionState string

// An object starts with no motion state, until it has been seen long enough.
const (
	StateUnknown    MotionState = ""
	StateMoving     MotionState = "moving"
	StateStationary MotionState = "stationary"
)

// Event is something that changed. Positions are the foot point, in image coordinates
// (and on the ground in metres when calibrated); TS is the frame's time.
type Event struct {
	Type     EventType   `json:"type"`
	Cam      string      `json:"cam"`
	TS       time.Time   `json:"ts"`
	ID       int         `json:"id"`
	Label    string      `json:"label"`
	Score    float32     `json:"score,omitempty"`
	X        float64     `json:"x"`
	Y        float64     `json:"y"`
	Ground   *geom.Point `json:"ground,omitempty"`
	Speed    float64     `json:"speed"`
	Arrived  bool        `json:"arrived"`            // seen moving at some point
	Occluded bool        `json:"occluded,omitempty"` // the foot point is estimated
	Zone     string      `json:"zone,omitempty"`
	Dwell    float64     `json:"dwell,omitempty"`     // zone.leave: seconds inside
	StillFor float64     `json:"still_for,omitempty"` // zone.stationary: seconds still inside
	Duration float64     `json:"duration,omitempty"`  // object.end: seconds tracked
	Zones    []string    `json:"zones,omitempty"`     // object.end: zones visited
	// Reason is set on the events of an update without a frame: ReasonNoFrames.
	Reason string `json:"reason,omitempty"`

	// zone.approach
	Level       string   `json:"level,omitempty"`    // none, notice, warning, critical
	Distance    *float64 `json:"distance,omitempty"` // metres from the zone's edge (0: inside)
	ETA         *float64 `json:"eta,omitempty"`      // seconds to reach it at the current pace
	AdultNearby bool     `json:"adult_nearby,omitempty"`
	Lost        bool     `json:"lost,omitempty"` // the person isn't seen now: the level holds

	// people
	Continues int      `json:"continues,omitempty"` // the person's earlier track (it broke)
	Child     *float64 `json:"child,omitempty"`     // probability of being a child, 0–1 (pose)
	Class     string   `json:"class,omitempty"`     // child, adult, or empty while undecided
	Posture   string   `json:"posture,omitempty"`
	Height    float64  `json:"height,omitempty"` // metres, measured while standing
}

// Object is the current state of one tracked object.
type Object struct {
	ID       int         `json:"id"`
	Label    string      `json:"label"`
	Score    float32     `json:"score"`
	X        float64     `json:"x"`
	Y        float64     `json:"y"`
	Ground   *geom.Point `json:"ground,omitempty"`
	VX       float64     `json:"vx"` // image widths per second
	VY       float64     `json:"vy"` // image heights per second
	Speed    float64     `json:"speed"`
	State    MotionState `json:"state,omitempty"`
	Arrived  bool        `json:"arrived"`
	Lost     bool        `json:"lost,omitempty"` // not seen in this frame: position predicted
	Occluded bool        `json:"occluded,omitempty"`
	Zones    []string    `json:"zones,omitempty"`
	Since    time.Time   `json:"since"`
	// people
	Continues int      `json:"continues,omitempty"` // the person's earlier track (it broke)
	Child     *float64 `json:"child,omitempty"`     // probability of being a child, 0–1 (pose)
	Class     string   `json:"class,omitempty"`     // child, adult, or empty while undecided
	Posture   string   `json:"posture,omitempty"`
	Height    float64  `json:"height,omitempty"` // metres, measured while standing
}

// ZoneState is a zone's occupancy by label.
type ZoneState struct {
	Zone   string         `json:"zone"`
	Counts map[string]int `json:"counts"`
}

// PointState is a point's level (0–1), with the object setting it and how many seconds
// it needs to reach the point (absent when it isn't approaching).
type PointState struct {
	Point string   `json:"point"`
	Level float64  `json:"level"`
	ID    int      `json:"id,omitempty"`
	ETA   *float64 `json:"eta,omitempty"`
}

// GuardState is a guarded zone's alert: its most severe person (Level none when calm).
type GuardState struct {
	Zone     string   `json:"zone"`
	Level    string   `json:"level"`
	ID       int      `json:"id,omitempty"`
	Distance *float64 `json:"distance,omitempty"`
	ETA      *float64 `json:"eta,omitempty"`
	Child    *float64 `json:"child,omitempty"`
	Lost     bool     `json:"lost,omitempty"`
}

// Output is what one frame changed: events, every object's state, and the zones, points
// and guards whose state changed.
type Output struct {
	Events  []Event
	Objects []Object
	Zones   []ZoneState
	Points  []PointState
	Guards  []GuardState
}

type object struct {
	id        int
	label     string
	first     time.Time
	track     track.Track
	pos       geom.Point // foot, image
	groundPos geom.Point
	onGround  bool
	speed     float64

	state      MotionState
	arrived    bool
	fastFrames int       // consecutive frames above MoveSpeed
	stillSince time.Time // start of the current run below StillSpeed (zero if none)

	zones   map[string]*membership
	visited []string

	person    *person.Tracker // people only
	continues int             // the earlier track this one continues (0: none)
	succeeded bool            // a later track took over this one (lost, may still end)
}

// gone is a person whose track ended recently, for a new track to continue.
type gone struct {
	o   *object
	end time.Time
}

// class is the person's class so far (Undecided for other labels).
func (o *object) class() person.Class {
	if o.person == nil {
		return person.Undecided
	}
	return o.person.Class()
}

type membership struct {
	in              bool
	insideFrames    int
	enteredAt       time.Time
	lastInside      time.Time
	stationaryFired bool
}

type zone struct {
	cfg    ZoneConfig
	labels map[string]bool
	counts map[string]int // last published
	ground geom.Polygon   // on the ground, metres (nil without calibration)

	guards        map[int]*guardTrack // per person
	guardLast     guardState
	guardReported bool
}

func (z *zone) accepts(label string) bool { return z.labels == nil || z.labels[label] }

type point struct {
	cfg       PointConfig
	labels    map[string]bool
	at        geom.Point // ground metres, or image heights (not for areas)
	area      geom.Polygon
	level     float64 // current (held) level
	heldUntil time.Time
	id        int
	eta       *float64
	published float64
	reported  bool
}

func (p *point) accepts(label string) bool { return p.labels == nil || p.labels[label] }

// String is a one-line description for logs, e.g.
// "zone.stationary street #9 car (0.18,0.59) still 30s arrived".
func (e Event) String() string {
	var b strings.Builder
	fmt.Fprintf(&b, "%s", e.Type)
	if e.Zone != "" {
		fmt.Fprintf(&b, " %s", e.Zone)
	}
	fmt.Fprintf(&b, " #%d %s (%.3f,%.3f)", e.ID, e.Label, e.X, e.Y)
	if e.Ground != nil {
		fmt.Fprintf(&b, " ground (%.2f,%.2f) m", e.Ground.X, e.Ground.Y)
	}
	if e.Speed > 0 {
		fmt.Fprintf(&b, " speed %.2f", e.Speed)
	}
	switch {
	case e.StillFor > 0:
		fmt.Fprintf(&b, " still %.0fs", e.StillFor)
	case e.Dwell > 0:
		fmt.Fprintf(&b, " dwell %.1fs", e.Dwell)
	case e.Duration > 0:
		fmt.Fprintf(&b, " after %.1fs zones %v", e.Duration, e.Zones)
	}
	if e.Level != "" {
		fmt.Fprintf(&b, " level %s", e.Level)
		if e.Distance != nil {
			fmt.Fprintf(&b, " at %.1fm", *e.Distance)
		}
		if e.ETA != nil {
			fmt.Fprintf(&b, " eta %.1fs", *e.ETA)
		}
		if e.AdultNearby {
			b.WriteString(" adult-nearby")
		}
		if e.Lost {
			b.WriteString(" lost")
		}
	}
	if e.Continues > 0 {
		fmt.Fprintf(&b, " continues #%d", e.Continues)
	}
	if e.Reason != "" {
		fmt.Fprintf(&b, " (%s)", e.Reason)
	}
	if e.Class != "" || e.Child != nil {
		fmt.Fprintf(&b, " [%s", cmpOr(e.Class, "undecided"))
		if e.Child != nil {
			fmt.Fprintf(&b, " p=%.2f", *e.Child)
		}
		if e.Height > 0 {
			fmt.Fprintf(&b, " %.2fm", e.Height)
		}
		if e.Posture != "" {
			fmt.Fprintf(&b, " %s", e.Posture)
		}
		b.WriteString("]")
	}
	if e.Arrived {
		b.WriteString(" arrived")
	}
	if e.Occluded {
		b.WriteString(" occluded")
	}
	return b.String()
}

// String is "zone street {car:2}".
func (z ZoneState) String() string { return fmt.Sprintf("zone %s %v", z.Zone, z.Counts) }

// String is "point light_1 0.80 #3 eta 1.2s".
func (p PointState) String() string {
	s := fmt.Sprintf("point %s %.2f", p.Point, p.Level)
	if p.ID != 0 {
		s += fmt.Sprintf(" #%d", p.ID)
	}
	if p.ETA != nil {
		s += fmt.Sprintf(" eta %.1fs", *p.ETA)
	}
	return s
}

// Labels groups the frame's objects by label ("where are the cats"): each label's
// objects, with image and (when calibrated) ground positions. Labels with nothing in view
// are absent.
func (o Output) Labels() map[string][]Object {
	m := map[string][]Object{}
	for _, obj := range o.Objects {
		m[obj.Label] = append(m[obj.Label], obj)
	}
	return m
}

func cmpOr(a, b string) string {
	if a != "" {
		return a
	}
	return b
}

// String is "guard pool warning #3 at 1.1m eta 2.0s".
func (g GuardState) String() string {
	var b strings.Builder
	fmt.Fprintf(&b, "guard %s %s", g.Zone, g.Level)
	if g.ID > 0 {
		fmt.Fprintf(&b, " #%d", g.ID)
	}
	if g.Distance != nil {
		fmt.Fprintf(&b, " at %.1fm", *g.Distance)
	}
	if g.ETA != nil {
		fmt.Fprintf(&b, " eta %.1fs", *g.ETA)
	}
	if g.Lost {
		b.WriteString(" lost")
	}
	return b.String()
}
