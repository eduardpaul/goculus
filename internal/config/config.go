// Package config loads goculus's config.yaml (see docs/main.md, Configuration). Unknown
// keys are errors, so a misspelled one isn't silently ignored.
package config

import (
	"bytes"
	"errors"
	"fmt"
	"math"
	"os"
	"slices"
	"strconv"
	"strings"
	"time"

	"gopkg.in/yaml.v3"

	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/scene"
	"github.com/eduardpaul/goculus/internal/track"
)

// File is the whole configuration.
type File struct {
	Go2RTC   string            `yaml:"go2rtc"`
	MQTT     MQTT              `yaml:"mqtt"`
	HTTP     HTTP              `yaml:"http"`
	Security Security          `yaml:"security"`
	Record   Record            `yaml:"record"`
	Detector Detector          `yaml:"detector"`
	Track    Track             `yaml:"track"`
	Cameras  map[string]Camera `yaml:"cameras"`
}

// MQTT is the broker connection.
type MQTT struct {
	URL      string `yaml:"url"`
	User     string `yaml:"user"`
	Password string `yaml:"password"`
	// PasswordFile holds the password instead (a Docker secret: /run/secrets/…).
	PasswordFile string `yaml:"password_file"`
	Prefix       string `yaml:"prefix"`
}

// Secret is the MQTT password: Password, or the content of PasswordFile (trimmed).
func (m MQTT) Secret() (string, error) {
	if m.PasswordFile == "" {
		return m.Password, nil
	}
	b, err := os.ReadFile(m.PasswordFile)
	if err != nil {
		return "", fmt.Errorf("config: mqtt password_file: %w", err)
	}
	return strings.TrimSpace(string(b)), nil
}

// HTTP is the API listener.
type HTTP struct {
	Listen string `yaml:"listen"`
}

// Security protects the API.
type Security struct {
	AuthToken string `yaml:"auth_token"`
}

// Record is the rolling recording.
type Record struct {
	Dir     string        `yaml:"dir"`
	Retain  time.Duration `yaml:"retain"`
	Segment time.Duration `yaml:"segment"`
}

// Detector selects the detector plugin.
type Detector struct {
	Type   string   `yaml:"type"`
	Model  string   `yaml:"model"`
	Pose   string   `yaml:"pose"` // pose model: people's keypoints (posture, child or adult)
	FPS    float64  `yaml:"fps"`
	Decode string   `yaml:"decode"` // all | keyframes
	Batch  int      `yaml:"batch"`
	Labels []string `yaml:"labels"`
	// Stall restarts a camera's ffmpeg after this long without a frame (source.Config.Stall;
	// 0 = its default, 20 s).
	Stall time.Duration `yaml:"stall"`
}

// Track overrides the tracker's defaults (track.DefaultConfig).
type Track struct {
	MaxLost     time.Duration `yaml:"max_lost"`
	Gate        *float64      `yaml:"gate"`
	Occlusion   *bool         `yaml:"occlusion"`
	MaxOccluded time.Duration `yaml:"max_occluded"`
}

// Camera is one camera: its go2rtc streams and its scene.
type Camera struct {
	Detect    string             `yaml:"detect"`
	Record    string             `yaml:"record"`
	Latency   time.Duration      `yaml:"latency"`
	Labels    []string           `yaml:"labels"`
	MinScore  map[string]float32 `yaml:"min_score"`
	Ignore    []Polygon          `yaml:"ignore"`
	Ground    []GroundRef        `yaml:"ground"`
	Verticals []VerticalRef      `yaml:"verticals"`
	Lens      Lens               `yaml:"lens"`
	Motion    Motion             `yaml:"motion"`
	Zones     map[string]Zone    `yaml:"zones"`
	Points    map[string]Point   `yaml:"points"`
}

// XY is a point written [x, y].
type XY [2]float64

// Point converts to geom.
func (p XY) Point() geom.Point { return geom.Point{X: p[0], Y: p[1]} }

// Polygon is a list of [x, y].
type Polygon []XY

// Geom converts to geom.
func (pg Polygon) Geom() geom.Polygon {
	out := make(geom.Polygon, len(pg))
	for i, p := range pg {
		out[i] = p.Point()
	}
	return out
}

// GroundRef is a calibration mark: where it is on the image and on the ground (metres).
type GroundRef struct {
	Image  XY `yaml:"image"`
	Ground XY `yaml:"ground"`
}

// Lens is a camera's lens distortion: lines (image points along things straight in the
// world: fence tops, pool edges, tile joints), or its coefficients.
type Lens struct {
	Lines []Polygon `yaml:"lines"`
	K1    float64   `yaml:"k1"`
	K2    float64   `yaml:"k2"`
}

// VerticalRef is something of known height standing on the ground (a wall corner, a
// post): its bottom and top on the image, and its height.
type VerticalRef struct {
	Bottom XY     `yaml:"bottom"`
	Top    XY     `yaml:"top"`
	Height Metres `yaml:"height"`
}

// Metres is a distance: a number of metres, or a string with a unit ("3m", "150cm").
type Metres float64

// UnmarshalYAML reads 3, 2.5, "3m", "150cm" or "0".
func (m *Metres) UnmarshalYAML(n *yaml.Node) error {
	var f float64
	if err := n.Decode(&f); err == nil {
		*m = Metres(f)
		return nil
	}
	var s string
	if err := n.Decode(&s); err != nil {
		return fmt.Errorf("line %d: a distance (3, \"3m\", \"150cm\")", n.Line)
	}
	s = strings.TrimSpace(s)
	scale := 1.0
	switch {
	case strings.HasSuffix(s, "cm"):
		s, scale = strings.TrimSuffix(s, "cm"), 0.01
	case strings.HasSuffix(s, "m"):
		s = strings.TrimSuffix(s, "m")
	}
	// The whole number, nothing after it: "1,5m" or "5ft" must be errors, not 1 or 5 m.
	f, err := strconv.ParseFloat(strings.TrimSpace(s), 64)
	if err != nil || math.IsNaN(f) || math.IsInf(f, 0) {
		return fmt.Errorf("line %d: bad distance %q (3, \"3m\", \"150cm\")", n.Line, n.Value)
	}
	*m = Metres(f * scale)
	return nil
}

// Motion overrides the scene's motion thresholds.
type Motion struct {
	Still      time.Duration `yaml:"still"`
	StillSpeed float64       `yaml:"still_speed"`
	MoveSpeed  float64       `yaml:"move_speed"`
}

// Zone is a named area: a polygon on the image, or on the ground in metres.
type Zone struct {
	Polygon    Polygon       `yaml:"polygon"`
	Ground     Polygon       `yaml:"ground"`
	Guard      *Guard        `yaml:"guard"`
	Labels     []string      `yaml:"labels"`
	Inertia    int           `yaml:"inertia"`
	Leave      time.Duration `yaml:"leave"`
	Stationary time.Duration `yaml:"stationary"`
}

// Guard raises alerts as people approach the zone (see scene.GuardConfig).
type Guard struct {
	Who            string        `yaml:"who"` // child (default) | any
	UnknownAsChild *bool         `yaml:"unknown_as_child"`
	Notice         *GuardLevel   `yaml:"notice"`
	Warning        *GuardLevel   `yaml:"warning"`
	Critical       *GuardLevel   `yaml:"critical"`
	AdultNearby    Metres        `yaml:"adult_nearby"`
	Hold           time.Duration `yaml:"hold"`
	Lead           time.Duration `yaml:"lead"`
}

// GuardLevel is one level's thresholds: within a distance of the zone, or reaching it
// within an ETA.
type GuardLevel struct {
	Within Metres        `yaml:"within"`
	ETA    time.Duration `yaml:"eta"`
}

func (l *GuardLevel) scene() *scene.GuardLevel {
	if l == nil {
		return nil
	}
	return &scene.GuardLevel{Within: float64(l.Within), ETA: l.ETA}
}

// Point is a named spot, on the image (at) or on the ground (ground, metres).
type Point struct {
	At     *XY           `yaml:"at"`
	Ground *XY           `yaml:"ground"`
	Area   Polygon       `yaml:"area"` // metres on the ground
	Fade   Metres        `yaml:"fade"` // with area (1.5 m)
	Moved  bool          `yaml:"moved"`
	Radius float64       `yaml:"radius"`
	Labels []string      `yaml:"labels"`
	Lead   time.Duration `yaml:"lead"`
	Hold   time.Duration `yaml:"hold"`
	Step   float64       `yaml:"step"`
}

// Load reads and checks a configuration file.
func Load(path string) (*File, error) {
	b, err := os.ReadFile(path)
	if err != nil {
		return nil, err
	}
	return Parse(b)
}

// Parse reads and checks a configuration.
func Parse(b []byte) (*File, error) {
	dec := yaml.NewDecoder(bytes.NewReader(b))
	dec.KnownFields(true)
	var f File
	if err := dec.Decode(&f); err != nil {
		return nil, fmt.Errorf("config: %w", err)
	}
	var errs []error
	for _, name := range f.CameraNames() {
		c := f.Cameras[name]
		errs = append(errs, checkName("camera", name))
		for z := range c.Zones {
			errs = append(errs, checkName("camera "+name+": zone", z))
		}
		for p := range c.Points {
			errs = append(errs, checkName("camera "+name+": point", p))
		}
		if _, err := scene.New(c.Scene(name, 0)); err != nil {
			errs = append(errs, fmt.Errorf("camera %s: %w", name, err))
		}
	}
	if f.MQTT.Password != "" && f.MQTT.PasswordFile != "" {
		errs = append(errs, errors.New("mqtt: password and password_file are exclusive"))
	}
	if f.Detector.Decode != "" && f.Detector.Decode != "all" && f.Detector.Decode != "keyframes" {
		errs = append(errs, fmt.Errorf("detector: decode %q, want all or keyframes", f.Detector.Decode))
	}
	if f.Detector.Stall < 0 {
		errs = append(errs, errors.New("detector: stall must be ≥ 0"))
	}
	if f.Track.Gate != nil && *f.Track.Gate < 0 {
		errs = append(errs, errors.New("track: gate must be ≥ 0"))
	}
	if err := errors.Join(errs...); err != nil {
		return nil, fmt.Errorf("config: %w", err)
	}
	return &f, nil
}

// checkName rejects names that can't be MQTT topic levels.
func checkName(what, name string) error {
	if name == "" || strings.ContainsAny(name, "/+#") {
		return fmt.Errorf("%s %q: names can't be empty or contain / + #", what, name)
	}
	return nil
}

// StreamURL is the URL of a go2rtc stream: stream itself when it is already a URL (or a
// file path), else go2rtc's RTSP address (default rtsp://127.0.0.1:8554) + "/" + stream.
func (f *File) StreamURL(stream string) string {
	if strings.Contains(stream, "://") || strings.HasPrefix(stream, "/") {
		return stream
	}
	base := f.Go2RTC
	if base == "" {
		base = "rtsp://127.0.0.1:8554"
	}
	return strings.TrimSuffix(base, "/") + "/" + stream
}

// Labels is what the detector must report: detector.labels if set, else every label the
// cameras follow (nil, all of them, when a camera follows every label).
func (f *File) Labels() []string {
	if f.Detector.Labels != nil {
		return f.Detector.Labels
	}
	seen := map[string]bool{}
	var labels []string
	for _, name := range f.CameraNames() {
		c := f.Cameras[name]
		if c.Labels == nil {
			return nil
		}
		for _, l := range c.Labels {
			if !seen[l] {
				seen[l] = true
				labels = append(labels, l)
			}
		}
	}
	return labels
}

// CameraNames lists the cameras, sorted.
func (f *File) CameraNames() []string {
	names := make([]string, 0, len(f.Cameras))
	for n := range f.Cameras {
		names = append(names, n)
	}
	slices.Sort(names)
	return names
}

// Tracker applies the track section to the defaults for fps.
func (f *File) Tracker(fps float64) track.Config {
	c := track.DefaultConfig(fps)
	if f.Track.MaxLost > 0 {
		c.MaxLost = f.Track.MaxLost
	}
	if f.Track.Gate != nil {
		c.Gate = *f.Track.Gate
	}
	if f.Track.Occlusion != nil {
		c.Occlusion = *f.Track.Occlusion
	}
	if f.Track.MaxOccluded > 0 {
		c.MaxOccluded = f.Track.MaxOccluded
	}
	return c
}

// Scene is the camera's scene configuration; aspect is the camera's width/height (0: the
// scene's default).
func (c Camera) Scene(name string, aspect float64) scene.Config {
	sc := scene.Config{
		Cam: name, Aspect: aspect, Labels: c.Labels, MinScore: c.MinScore,
		Motion: scene.Motion{Still: c.Motion.Still, StillSpeed: c.Motion.StillSpeed, MoveSpeed: c.Motion.MoveSpeed},
	}
	for _, pg := range c.Ignore {
		sc.Ignore = append(sc.Ignore, pg.Geom())
	}
	for _, g := range c.Ground {
		sc.Ground = append(sc.Ground, scene.GroundRef{Image: g.Image.Point(), Ground: g.Ground.Point()})
	}
	sc.Lens = scene.LensConfig{K1: c.Lens.K1, K2: c.Lens.K2}
	for _, ln := range c.Lens.Lines {
		sc.Lens.Lines = append(sc.Lens.Lines, ln.Geom())
	}
	for _, v := range c.Verticals {
		sc.Verticals = append(sc.Verticals, geom.VerticalRef{Bottom: v.Bottom.Point(), Top: v.Top.Point(), Height: float64(v.Height)})
	}
	for _, n := range sortedKeys(c.Zones) {
		z := c.Zones[n]
		zc := scene.ZoneConfig{Name: n, Labels: z.Labels, Inertia: z.Inertia, Leave: z.Leave, Stationary: z.Stationary}
		if z.Polygon != nil {
			zc.Polygon = z.Polygon.Geom()
		}
		if z.Ground != nil {
			zc.Ground = z.Ground.Geom()
		}
		if g := z.Guard; g != nil {
			zc.Guard = &scene.GuardConfig{
				Who: g.Who, UnknownAsChild: g.UnknownAsChild, AdultNearby: float64(g.AdultNearby),
				Notice: g.Notice.scene(), Warning: g.Warning.scene(), Critical: g.Critical.scene(),
				Hold: g.Hold, Lead: g.Lead,
			}
		}
		sc.Zones = append(sc.Zones, zc)
	}
	for _, n := range sortedKeys(c.Points) {
		p := c.Points[n]
		pc := scene.PointConfig{Name: n, Radius: p.Radius, Labels: p.Labels, Lead: p.Lead, Hold: p.Hold, Step: p.Step,
			Fade: float64(p.Fade), Moved: p.Moved}
		if p.Area != nil {
			pc.Area = p.Area.Geom()
		}
		if p.At != nil {
			pt := p.At.Point()
			pc.At = &pt
		}
		if p.Ground != nil {
			pt := p.Ground.Point()
			pc.Ground = &pt
		}
		sc.Points = append(sc.Points, pc)
	}
	return sc
}

func sortedKeys[V any](m map[string]V) []string {
	keys := make([]string, 0, len(m))
	for k := range m {
		keys = append(keys, k)
	}
	slices.Sort(keys)
	return keys
}
