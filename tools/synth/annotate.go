package main

import (
	"fmt"
	"image"
	"image/color"
	"slices"
	"strings"
	"time"

	"github.com/eduardpaul/goculus/internal/config"
	"github.com/eduardpaul/goculus/internal/detect"
	"github.com/eduardpaul/goculus/internal/geom"
	"github.com/eduardpaul/goculus/internal/overlay"
	"github.com/eduardpaul/goculus/internal/scene"
	"github.com/eduardpaul/goculus/internal/sim"
	"github.com/eduardpaul/goculus/internal/track"
)

// annotator runs what goculus runs on a camera (tracker and scene, configured from the
// generated config) on the simulated detections, and draws what it concludes on each
// frame: people coloured by class with their height and posture, guarded zones coloured
// by their alert level, and the latest approach events.
type annotator struct {
	sc     *sim.Scene
	tr     *track.Tracker
	scn    *scene.Scene
	zones  map[string][]geom.Point // image outline of each zone (from the sim's camera)
	levels map[string]string       // zone → current guard level
	lights map[string][]geom.Point // image outline of each light's area
	lit    map[string]float64      // light → its level
	recent []shown                 // approach events still on screen
}

type shown struct {
	until time.Time
	text  string
	level string
}

func newAnnotator(sc *sim.Scene, cfgYAML []byte, cam string) (*annotator, error) {
	f, err := config.Parse(cfgYAML)
	if err != nil {
		return nil, err
	}
	aspect := float64(sc.Camera.Width) / float64(sc.Camera.Height)
	scn, err := scene.New(f.Cameras[cam].Scene(cam, aspect))
	if err != nil {
		return nil, err
	}
	tc := f.Tracker(sc.FPS)
	tc.Aspect = aspect
	a := &annotator{sc: sc, tr: track.New(tc), scn: scn, zones: map[string][]geom.Point{}, levels: map[string]string{},
		lights: map[string][]geom.Point{}, lit: map[string]float64{}}
	for name, z := range sc.Zones {
		a.zones[name] = outline(sc, z.Ground)
	}
	for name, p := range sc.Points {
		if p.Area != nil {
			a.lights[name] = outline(sc, p.Area)
		}
	}
	return a, nil
}

// outline is a ground polygon as the sim's camera sees it.
func outline(sc *sim.Scene, pg []sim.P2) []geom.Point {
	var out []geom.Point
	for i, p := range pg {
		q := pg[(i+1)%len(pg)]
		for k := range 20 {
			t := float64(k) / 20
			if x, y, _, ok := sc.Camera.Project(sim.Vec3{X: p[0] + t*(q[0]-p[0]), Y: p[1] + t*(q[1]-p[1])}); ok {
				out = append(out, geom.Point{X: x, Y: y})
			}
		}
	}
	return out
}

var levelColour = map[string]color.RGBA{
	"":         overlay.Cyan,
	"none":     overlay.Cyan,
	"notice":   overlay.Yellow,
	"warning":  overlay.Orange,
	"critical": overlay.Red,
}

var classColour = map[string]color.RGBA{
	"child": overlay.Magenta,
	"adult": overlay.Green,
	"":      overlay.Yellow,
}

var bones = [][2]int{{5, 6}, {5, 7}, {7, 9}, {6, 8}, {8, 10}, {5, 11}, {6, 12}, {11, 12}, {11, 13}, {13, 15}, {12, 14}, {14, 16}}

// frame tracks this frame's detections and draws the result on img.
func (a *annotator) frame(img *image.RGBA, ts time.Time, t float64, dets []detect.Det) *image.RGBA {
	dets = slices.DeleteFunc(dets, func(d detect.Det) bool { return !a.scn.Keep(d) })
	res := a.tr.Update(dets, ts)
	out := a.scn.Update(ts, res)
	for _, g := range out.Guards {
		a.levels[g.Zone] = g.Level
	}
	for _, p := range out.Points {
		a.lit[p.Point] = p.Level
	}
	for _, e := range out.Events {
		if e.Type == scene.EventZoneApproach {
			txt := fmt.Sprintf("%5.1fs %s #%d %s", t, e.Zone, e.ID, strings.ToUpper(e.Level))
			if e.Distance != nil {
				txt += fmt.Sprintf(" %.1fm", *e.Distance)
			}
			if e.ETA != nil {
				txt += fmt.Sprintf(" eta %.1fs", *e.ETA)
			}
			if e.AdultNearby {
				txt += " adult nearby"
			}
			if e.Lost {
				txt += " (lost)"
			}
			txt += " " + cmpOr(e.Class, "undecided")
			a.recent = append(a.recent, shown{until: ts.Add(8 * time.Second), text: txt, level: e.Level})
		}
	}
	a.recent = slices.DeleteFunc(a.recent, func(s shown) bool { return ts.After(s.until) })
	if len(a.recent) > 6 {
		a.recent = a.recent[len(a.recent)-6:]
	}

	c := overlay.New(img)
	names := make([]string, 0, len(a.zones))
	for n := range a.zones {
		names = append(names, n)
	}
	slices.Sort(names)
	for _, n := range names {
		l := a.levels[n]
		width := 2
		if l == "warning" || l == "critical" {
			width = 4
		}
		c.Polyline(a.zones[n], levelColour[l], width, true)
		c.Text(a.zones[n][0], n+" "+cmpOr(l, "none"), levelColour[l])
	}

	lights := make([]string, 0, len(a.lights))
	for n := range a.lights {
		lights = append(lights, n)
	}
	slices.Sort(lights)
	for _, n := range lights { // a light's area: brighter and thicker with its level
		l, pg := a.lit[n], a.lights[n]
		for i := range pg {
			c.Line(pg[i], pg[(i+1)%len(pg)], overlay.Yellow, 1+int(3*l), 0.25+0.75*l)
		}
		if len(pg) > 0 {
			c.Text(geom.Point{X: pg[0].X + 0.005, Y: pg[0].Y + 0.005}, fmt.Sprintf("%s %3.0f%%", n, 100*l), overlay.Yellow)
		}
	}

	views := map[int]scene.Object{}
	for _, o := range out.Objects {
		views[o.ID] = o
	}
	for _, tk := range res.Tracks {
		if tk.State != track.StateTracked {
			continue
		}
		v := views[tk.ID]
		col := classColour[v.Class]
		b := tk.Box
		c.Polyline([]geom.Point{{X: float64(b.X1), Y: float64(b.Y1)}, {X: float64(b.X2), Y: float64(b.Y1)},
			{X: float64(b.X2), Y: float64(b.Y2)}, {X: float64(b.X1), Y: float64(b.Y2)}}, col, 2, true)
		if len(tk.Keypoints) == detect.NumKeypoints {
			for _, bn := range bones {
				p, q := tk.Keypoints[bn[0]], tk.Keypoints[bn[1]]
				if p.Score > 0.3 && q.Score > 0.3 {
					c.Line(geom.Point{X: float64(p.X), Y: float64(p.Y)}, geom.Point{X: float64(q.X), Y: float64(q.Y)}, overlay.White, 1, 0.7)
				}
			}
		}
		label := fmt.Sprintf("#%d %s", tk.ID, cmpOr(v.Class, "?"))
		if v.Height > 0 {
			label += fmt.Sprintf(" %.2fm", v.Height)
		}
		if v.Posture != "" {
			label += " " + v.Posture
		}
		c.Text(geom.Point{X: float64(b.X1), Y: float64(b.Y1) - 0.03}, label, col)
	}

	c.Text(geom.Point{X: 0.01, Y: 0.01}, fmt.Sprintf("t=%5.1fs  goculus on synthetic detections (noise, misses)", t), overlay.White)
	for i, s := range a.recent {
		c.Text(geom.Point{X: 0.01, Y: 0.045 + 0.03*float64(i)}, s.text, levelColour[s.level])
	}
	return c.RGBA
}

func cmpOr(s, def string) string {
	if s == "" {
		return def
	}
	return s
}
