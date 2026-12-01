package scene

import (
	"errors"
	"fmt"
	"slices"
	"time"

	"github.com/eduardpaul/goculus/internal/detect"
	"github.com/eduardpaul/goculus/internal/geom"
)

// Config is one camera's scene. Zero fields take the defaults documented on each type.
type Config struct {
	Cam    string
	Aspect float64 // camera width/height, for distances in image units (default 16/9)

	// Labels the scene follows (nil: all). Detections of other classes are dropped by Keep.
	Labels []string
	// MinScore per label: detections below are dropped by Keep.
	MinScore map[string]float32
	// Ignore: detections whose foot point falls inside one of these are dropped by Keep.
	Ignore []geom.Polygon

	// Ground: image points with their positions on the ground, in metres (4 or more). With
	// it, positions, distances and speeds are on the ground plane, in metres.
	Ground []GroundRef
	// Verticals: things of known height standing on the ground (2 or more is best). With
	// Ground, people's heights are measured (see geom.Metrology).
	Verticals []geom.VerticalRef
	// Lens: the camera's lens distortion, applied to every image point before the ground
	// calibration and the heights (marks and verticals included).
	Lens LensConfig

	Motion Motion
	Zones  []ZoneConfig
	Points []PointConfig
}

// LensConfig gives the lens by straight lines (image points along things straight in
// the world: 2 or more lines of 3 or more points; 4+ lines of ~15 points fit it well), or
// by its coefficients.
type LensConfig struct {
	Lines  [][]geom.Point
	K1, K2 float64 // used when there are no Lines
}

// Build fits or makes the lens (nil when none is configured). aspect is the image's
// width/height.
func (lc LensConfig) Build(aspect float64) (*geom.Lens, geom.LensFit, error) {
	switch {
	case len(lc.Lines) > 0:
		return geom.FitLens(lc.Lines, aspect, nil, nil)
	case lc.K1 != 0 || lc.K2 != 0:
		l, err := geom.NewLens(lc.K1, lc.K2, aspect)
		return l, geom.LensFit{}, err
	}
	return nil, geom.LensFit{}, nil
}

// GroundRef pairs an image point with where it is on the ground (metres).
type GroundRef struct {
	Image, Ground geom.Point
}

// Motion sets when an object counts as moving or stationary. Speeds are in m/s with
// ground calibration, else in box heights per second.
type Motion struct {
	Still      time.Duration // below StillSpeed this long → stationary (10 s)
	StillSpeed float64       // 0.15 m/s, or 0.05 heights/s
	MoveSpeed  float64       // above it (for 3 frames) → moving, arrived: 0.4 m/s, or 0.2 heights/s
}

// ZoneConfig is a named area: a polygon on the image (Polygon) or on the ground in metres
// (Ground: measured, needs calibration).
type ZoneConfig struct {
	Name    string
	Polygon geom.Polygon
	Ground  geom.Polygon
	Labels  []string      // nil: every label the scene follows
	Inertia int           // consecutive frames inside before entering (3)
	Leave   time.Duration // outside, lost or gone this long before leaving (3 s)
	// Stationary: an object that stays still inside this long fires zone.stationary
	// (once until it moves again). 0: never.
	Stationary time.Duration
	// Guard raises zone.approach as people come close (a pool, a barbecue). Needs ground
	// calibration.
	Guard *GuardConfig
}

// GuardConfig sets when people near a zone raise an alert, and how loud.
type GuardConfig struct {
	// Who: "child" (default): people classified as children, and undecided ones when
	// UnknownAsChild (the default: when unsure, warn); "any": everyone.
	Who            string
	UnknownAsChild *bool
	// Levels, from mild to severe; at least one. A person reaches a level when they are
	// within its distance of the zone (0: inside it) or, moving towards it, would reach it
	// within its ETA.
	Notice, Warning, Critical *GuardLevel
	// AdultNearby: with an adult this close (metres) to the person, critical is lowered to
	// warning: someone is there. 0: off.
	AdultNearby float64
	Hold        time.Duration // a level holds this long after the cause goes (10 s)
	Lead        time.Duration // how far ahead movement is projected for the ETA (1 s)
}

// GuardLevel is one alert level's thresholds.
type GuardLevel struct {
	Within float64       // metres from the zone's edge (0: inside)
	ETA    time.Duration // reaching the zone within this (0: not used)
}

// PointConfig is a named spot (a light, a gate) whose level says how close the nearest
// object is. It is placed either on the image (At) or, with ground calibration, on the
// ground in metres (Ground: measured in the garden, shared by every camera).
type PointConfig struct {
	Name   string
	At     *geom.Point // image position
	Ground *geom.Point // ground position, metres (needs Config.Ground)
	Radius float64     // metres with ground, else image heights
	// Area: a stretch of ground (metres; needs Config.Ground) instead of a spot: the level
	// is 1 anywhere inside it and falls to 0 over Fade metres outside. A light that lights
	// a path or a pool's side rather than a spot. Exactly one of At, Ground and Area.
	Area geom.Polygon
	Fade float64 // metres (1.5), with Area
	// Moved: only objects seen moving count (Object.Arrived). A thing the detector takes
	// for a person but never moves (a coat on a chair, a statue) lights nothing; a person
	// who walked in and sat down keeps their light.
	Moved  bool
	Labels []string      // (person)
	Lead   time.Duration // also look at where objects will be this far ahead (1 s)
	Hold   time.Duration // keep a level this long before it drops (5 s)
	Step   float64       // publish when the level changes by this much (0.1)
}

const (
	defaultStill       = 10 * time.Second
	moveFrames         = 3 // frames above MoveSpeed before moving
	defaultInertia     = 3
	defaultLeave       = 3 * time.Second
	defaultLead        = time.Second
	defaultFade        = 1.5 // metres
	defaultHold        = 5 * time.Second
	defaultStep        = 0.1
	maxGroundRMS       = 0.5 // metres: worse than this, the ground points disagree
	maxVerticalError   = 0.3 // metres: a vertical measuring back further off is wrong
	groundStillSpeed   = 0.15
	groundMoveSpeed    = 0.4
	imageStillSpeed    = 0.05
	imageMoveSpeed     = 0.2
	defaultPointLabel  = "person"
	defaultAspectRatio = 16.0 / 9
)

// withDefaults fills zero fields and checks the configuration.
func (c Config) withDefaults() (Config, error) {
	var errs []error
	if c.Aspect <= 0 {
		c.Aspect = defaultAspectRatio
	}
	calibrated := len(c.Ground) > 0
	if len(c.Verticals) > 0 && !calibrated {
		errs = append(errs, errors.New("verticals need the ground calibration"))
	}
	if c.Motion.Still == 0 {
		c.Motion.Still = defaultStill
	}
	if c.Motion.StillSpeed == 0 {
		c.Motion.StillSpeed = map[bool]float64{true: groundStillSpeed, false: imageStillSpeed}[calibrated]
	}
	if c.Motion.MoveSpeed == 0 {
		c.Motion.MoveSpeed = map[bool]float64{true: groundMoveSpeed, false: imageMoveSpeed}[calibrated]
	}
	if c.Motion.MoveSpeed <= c.Motion.StillSpeed {
		errs = append(errs, fmt.Errorf("motion: move_speed %g must be above still_speed %g",
			c.Motion.MoveSpeed, c.Motion.StillSpeed))
	}
	errs = append(errs, checkLabels("labels", c.Labels))
	for i, pg := range c.Ignore {
		if err := pg.Validate(); err != nil {
			errs = append(errs, fmt.Errorf("ignore %d: %w", i, err))
		}
	}
	names := map[string]bool{}
	for i := range c.Zones {
		z := &c.Zones[i]
		if z.Name == "" || names[z.Name] {
			errs = append(errs, fmt.Errorf("zone %d: name %q missing or repeated", i, z.Name))
		}
		names[z.Name] = true
		switch {
		case (z.Polygon == nil) == (z.Ground == nil):
			errs = append(errs, fmt.Errorf("zone %s: give either polygon (image) or ground (metres)", z.Name))
		case z.Polygon != nil:
			if err := z.Polygon.Validate(); err != nil {
				errs = append(errs, fmt.Errorf("zone %s: %w", z.Name, err))
			}
		case len(z.Ground) < 3:
			errs = append(errs, fmt.Errorf("zone %s: ground polygon needs at least 3 points", z.Name))
		case !calibrated:
			errs = append(errs, fmt.Errorf("zone %s: ground needs the camera's ground calibration", z.Name))
		}
		if z.Guard != nil {
			errs = append(errs, z.Guard.check(z.Name, calibrated))
			if z.Labels != nil && !slices.Contains(z.Labels, "person") { // it would never alarm
				errs = append(errs, fmt.Errorf("zone %s: a guard watches people: add person to its labels", z.Name))
			}
		}
		errs = append(errs, checkLabels("zone "+z.Name, z.Labels))
		z.Inertia = max(z.Inertia, 0)
		if z.Inertia == 0 {
			z.Inertia = defaultInertia
		}
		if z.Leave == 0 {
			z.Leave = defaultLeave
		}
	}
	names = map[string]bool{}
	for i := range c.Points {
		p := &c.Points[i]
		if p.Name == "" || names[p.Name] {
			errs = append(errs, fmt.Errorf("point %d: name %q missing or repeated", i, p.Name))
		}
		names[p.Name] = true
		given := 0
		for _, ok := range []bool{p.At != nil, p.Ground != nil, p.Area != nil} {
			if ok {
				given++
			}
		}
		switch {
		case given != 1:
			errs = append(errs, fmt.Errorf("point %s: give one of at (image), ground (metres) or area (metres)", p.Name))
		case p.Area != nil:
			if !calibrated {
				errs = append(errs, fmt.Errorf("point %s: area needs the camera's ground calibration", p.Name))
			}
			if len(p.Area) < 3 {
				errs = append(errs, fmt.Errorf("point %s: area needs at least 3 points", p.Name))
			}
			if p.Radius != 0 {
				errs = append(errs, fmt.Errorf("point %s: an area has fade, not radius", p.Name))
			}
			if p.Fade < 0 {
				errs = append(errs, fmt.Errorf("point %s: fade must be positive", p.Name))
			}
			if p.Fade == 0 {
				p.Fade = defaultFade
			}
		case p.Radius <= 0:
			errs = append(errs, fmt.Errorf("point %s: radius must be positive", p.Name))
		case p.Ground != nil && !calibrated:
			errs = append(errs, fmt.Errorf("point %s: ground needs the camera's ground calibration", p.Name))
		case p.At != nil && (p.At.X < 0 || p.At.X > 1 || p.At.Y < 0 || p.At.Y > 1):
			errs = append(errs, fmt.Errorf("point %s: at (%g, %g) is outside the image (0–1)", p.Name, p.At.X, p.At.Y))
		}
		if p.Labels == nil {
			p.Labels = []string{defaultPointLabel}
		}
		errs = append(errs, checkLabels("point "+p.Name, p.Labels))
		if p.Lead == 0 {
			p.Lead = defaultLead
		}
		if p.Hold == 0 {
			p.Hold = defaultHold
		}
		if p.Step <= 0 {
			p.Step = defaultStep
		}
	}
	return c, errors.Join(errs...)
}

func checkLabels(where string, labels []string) error {
	for _, l := range labels {
		if detect.ClassID(l) < 0 {
			return fmt.Errorf("%s: unknown label %q", where, l)
		}
	}
	return nil
}

func labelSet(labels []string) map[string]bool {
	if labels == nil {
		return nil
	}
	m := make(map[string]bool, len(labels))
	for _, l := range labels {
		m[l] = true
	}
	return m
}

const (
	defaultGuardHold = 10 * time.Second
	defaultGuardLead = time.Second
)

// check validates a guard and fills its defaults.
func (g *GuardConfig) check(zone string, calibrated bool) error {
	var errs []error
	if !calibrated {
		errs = append(errs, fmt.Errorf("zone %s: guard needs the camera's ground calibration", zone))
	}
	switch g.Who {
	case "":
		g.Who = "child"
	case "child", "any":
	default:
		errs = append(errs, fmt.Errorf("zone %s: guard who %q, want child or any", zone, g.Who))
	}
	if g.UnknownAsChild == nil {
		t := true
		g.UnknownAsChild = &t
	}
	if g.Notice == nil && g.Warning == nil && g.Critical == nil {
		errs = append(errs, fmt.Errorf("zone %s: guard needs at least one level", zone))
	}
	for _, l := range []*GuardLevel{g.Notice, g.Warning, g.Critical} {
		if l != nil && (l.Within < 0 || l.ETA < 0) {
			errs = append(errs, fmt.Errorf("zone %s: guard distances and ETAs can't be negative", zone))
		}
	}
	if g.Hold == 0 {
		g.Hold = defaultGuardHold
	}
	if g.Lead == 0 {
		g.Lead = defaultGuardLead
	}
	return errors.Join(errs...)
}
