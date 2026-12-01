// Package sim renders synthetic camera scenes with people in them, and the ground truth a
// perfect detector would see, so goculus can be tested end to end (calibration, heights,
// posture, child or adult, guard zones) before real cameras exist.
//
// A scene is a flat ground (z = 0, metres) with coloured regions (tiles, lawn, a pool),
// vertical walls and posts, a pinhole camera (optionally with barrel distortion), and
// people walking along paths in postures (standing, crouching, sitting, crawling), with
// adult, child or toddler body proportions. The renderer draws the static background once
// and the people per frame; the ground truth is each person's box and 17 COCO keypoints.
//
// The people are stick figures with volume: enough for a person to read the video and
// for the geometry to be exact, not enough for a real detector. Tests feed the ground
// truth (with detector-like noise) to the tracker and scene instead.
package sim

import (
	"fmt"
	"math"
	"os"
	"time"

	"gopkg.in/yaml.v3"
)

// Vec3 is a point or direction in the scene, metres (z up).
type Vec3 struct{ X, Y, Z float64 }

func (a Vec3) Add(b Vec3) Vec3    { return Vec3{a.X + b.X, a.Y + b.Y, a.Z + b.Z} }
func (a Vec3) Sub(b Vec3) Vec3    { return Vec3{a.X - b.X, a.Y - b.Y, a.Z - b.Z} }
func (a Vec3) Mul(k float64) Vec3 { return Vec3{a.X * k, a.Y * k, a.Z * k} }
func (a Vec3) Dot(b Vec3) float64 { return a.X*b.X + a.Y*b.Y + a.Z*b.Z }
func (a Vec3) Len() float64       { return math.Sqrt(a.Dot(a)) }
func (a Vec3) Norm() Vec3         { return a.Mul(1 / a.Len()) }
func (a Vec3) Cross(b Vec3) Vec3 {
	return Vec3{a.Y*b.Z - a.Z*b.Y, a.Z*b.X - a.X*b.Z, a.X*b.Y - a.Y*b.X}
}

// P2 is a point on the ground, written [x, y] in YAML.
type P2 [2]float64

// RGB is a colour, written [r, g, b].
type RGB [3]uint8

// Scene is a whole simulation, as loaded from YAML.
type Scene struct {
	Camera   Camera        `yaml:"camera"`
	FPS      float64       `yaml:"fps"`
	Duration time.Duration `yaml:"duration"`
	Sky      RGB           `yaml:"sky"`
	Ground   RGB           `yaml:"ground"` // ground outside every region
	Regions  []Region      `yaml:"regions"`
	Walls    []Wall        `yaml:"walls"`
	Posts    []Post        `yaml:"posts"`
	People   []Person      `yaml:"people"`
	// Marks: what an installer would measure, used to write the goculus config.
	Marks Marks `yaml:"marks"`
	// Zones and points for the generated config, on the ground (metres).
	Zones  map[string]ZoneSpec  `yaml:"zones"`
	Points map[string]PointSpec `yaml:"points"`
}

// Region is a coloured area of the ground: patio, lawn, pool cover.
type Region struct {
	Name    string  `yaml:"name"`
	Polygon []P2    `yaml:"polygon"`
	Color   RGB     `yaml:"color"`
	Tile    float64 `yaml:"tile"`  // tile size in metres, with grout lines (0: none)
	Grout   RGB     `yaml:"grout"` // grout colour
	Grain   float64 `yaml:"grain"` // brightness noise 0–1 (lawn)
}

// Wall is a vertical rectangle standing on the ground segment From–To.
type Wall struct {
	From     P2      `yaml:"from"`
	To       P2      `yaml:"to"`
	Bottom   float64 `yaml:"bottom"`
	Top      float64 `yaml:"top"`
	Color    RGB     `yaml:"color"`
	Block    P2      `yaml:"block"` // block size [w, h] with mortar lines (0: none)
	Openings []Opening
}

// Opening is a darker rectangle on a wall (a window, the barbecue's hearth): along the
// wall from S0 to S1 metres, from Z0 to Z1 high.
type Opening struct {
	S0, S1, Z0, Z1 float64
	Color          RGB
}

// Post is a vertical cylinder (a shower pole, a lamp post).
type Post struct {
	At     P2      `yaml:"at"`
	Radius float64 `yaml:"radius"`
	Height float64 `yaml:"height"`
	Color  RGB     `yaml:"color"`
}

// Marks are the calibration measurements.
type Marks struct {
	Ground    []P2       `yaml:"ground"`    // ground points (tile corners, pool corners)
	Verticals []Vertical `yaml:"verticals"` // things of known height (wall corners, posts)
	// Lines are things straight in the world (fence tops, pool edges), from one end to the
	// other (x, y, z), for the lens: the installer clicks 15 points along each.
	Lines [][2][3]float64 `yaml:"lines"`
	Noise float64         `yaml:"noise"` // measuring error, metres (σ)
	Click float64         `yaml:"click"` // image reading error, fraction of the image (σ)
}

// Vertical is a vertical edge of known height standing at At.
type Vertical struct {
	At     P2      `yaml:"at"`
	Height float64 `yaml:"height"`
}

// ZoneSpec is a zone for the generated config: a ground polygon, labels, and an optional
// guard (passed through as is).
type ZoneSpec struct {
	Ground []P2           `yaml:"ground"`
	Labels []string       `yaml:"labels"`
	Guard  map[string]any `yaml:"guard"`
}

// PointSpec is a point for the generated config.
type PointSpec struct {
	Ground *P2           `yaml:"ground"`
	Radius float64       `yaml:"radius"`
	Area   []P2          `yaml:"area"` // instead of ground and radius
	Fade   float64       `yaml:"fade"`
	Lead   time.Duration `yaml:"lead"`
	Hold   time.Duration `yaml:"hold"`
	Moved  bool          `yaml:"moved"`
	Labels []string      `yaml:"labels"`
}

// Load reads a scene.
func Load(path string) (*Scene, error) {
	b, err := os.ReadFile(path)
	if err != nil {
		return nil, err
	}
	var s Scene
	if err := yaml.Unmarshal(b, &s); err != nil {
		return nil, fmt.Errorf("sim: %s: %w", path, err)
	}
	return &s, s.Init()
}

// Init checks the scene and prepares the camera and people.
func (s *Scene) Init() error {
	if s.FPS <= 0 {
		s.FPS = 5
	}
	if err := s.Camera.init(); err != nil {
		return err
	}
	for i := range s.People {
		if err := s.People[i].init(); err != nil {
			return fmt.Errorf("sim: person %q: %w", s.People[i].Name, err)
		}
	}
	return nil
}

// Frames is the number of frames in the scene.
func (s *Scene) Frames() int { return int(s.Duration.Seconds() * s.FPS) }

// Time is the time of frame i since the start.
func (s *Scene) Time(i int) float64 { return float64(i) / s.FPS }

// Camera is a pinhole camera with optional radial (barrel) distortion.
type Camera struct {
	Pos    Vec3      `yaml:"-"`
	LookAt Vec3      `yaml:"-"`
	PosY   []float64 `yaml:"pos"`
	LookY  []float64 `yaml:"look_at"`
	HFOV   float64   `yaml:"hfov"` // horizontal field of view, degrees
	Width  int       `yaml:"width"`
	Height int       `yaml:"height"`
	K1     float64   `yaml:"k1"` // radial distortion (negative: barrel)
	K2     float64   `yaml:"k2"` // radial distortion, r⁴ term

	fwd, right, up Vec3
	f              float64 // focal length, pixels
}

func (c *Camera) init() error {
	if len(c.PosY) != 3 || len(c.LookY) != 3 {
		return fmt.Errorf("sim: camera pos and look_at need [x, y, z]")
	}
	c.Pos = Vec3{c.PosY[0], c.PosY[1], c.PosY[2]}
	c.LookAt = Vec3{c.LookY[0], c.LookY[1], c.LookY[2]}
	if c.Width <= 0 || c.Height <= 0 || c.HFOV <= 0 || c.HFOV >= 170 {
		return fmt.Errorf("sim: camera needs width, height and an hfov below 170°")
	}
	c.fwd = c.LookAt.Sub(c.Pos).Norm()
	c.right = c.fwd.Cross(Vec3{0, 0, 1}).Norm()
	c.up = c.right.Cross(c.fwd)
	c.f = float64(c.Width) / 2 / math.Tan(c.HFOV*math.Pi/360)
	return nil
}

// Project maps a scene point to the image, normalized (0–1). depth is the distance along
// the view axis; ok is false behind the camera.
func (c *Camera) Project(p Vec3) (x, y, depth float64, ok bool) {
	d := p.Sub(c.Pos)
	zc := d.Dot(c.fwd)
	if zc < 0.05 {
		return 0, 0, zc, false
	}
	xn, yn := d.Dot(c.right)/zc, -d.Dot(c.up)/zc
	r2 := xn*xn + yn*yn
	k := 1 + c.K1*r2 + c.K2*r2*r2
	return (float64(c.Width)/2 + c.f*xn*k) / float64(c.Width),
		(float64(c.Height)/2 + c.f*yn*k) / float64(c.Height), zc, true
}

// Ray is the viewing direction through pixel (px, py).
func (c *Camera) Ray(px, py float64) Vec3 {
	xd, yd := (px-float64(c.Width)/2)/c.f, (py-float64(c.Height)/2)/c.f
	xn, yn := xd, yd
	for range 6 { // undistort by fixed-point iteration
		r2 := xn*xn + yn*yn
		k := 1 + c.K1*r2 + c.K2*r2*r2
		xn, yn = xd/k, yd/k
	}
	return c.fwd.Add(c.right.Mul(xn)).Sub(c.up.Mul(yn)).Norm()
}

// PixelsPerMetre is how many pixels one metre spans at the given depth.
func (c *Camera) PixelsPerMetre(depth float64) float64 { return c.f / depth }
