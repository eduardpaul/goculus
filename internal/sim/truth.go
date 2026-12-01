package sim

import (
	"math"
	"math/rand/v2"

	"github.com/eduardpaul/goculus/internal/detect"
)

// Truth is what a perfect detector would see in one frame.
type Truth struct {
	Frame  int           `json:"frame"`
	T      float64       `json:"t"` // seconds since the start
	People []PersonTruth `json:"people"`
}

// PersonTruth is one person in a frame.
type PersonTruth struct {
	ID      int         `json:"id"` // 1-based index in the scene
	Name    string      `json:"name"`
	Kind    string      `json:"kind"`
	Height  float64     `json:"height"` // standing height, metres
	Posture Posture     `json:"posture"`
	Ground  P2          `json:"ground"` // position, metres
	Speed   float64     `json:"speed"`  // m/s
	Box     [4]float64  `json:"box"`    // x1, y1, x2, y2 normalized
	KP      [17]TruthKP `json:"kp"`
	InView  bool        `json:"in_view"` // the box is (at least partly) in the image
}

// TruthKP is a projected keypoint: Visible false when it is behind the body.
type TruthKP struct {
	X, Y    float64
	Visible bool
}

// Truth computes frame i's ground truth.
func (s *Scene) Truth(i int) Truth {
	tr := Truth{Frame: i, T: s.Time(i)}
	c := &s.Camera
	for k := range s.People {
		p := &s.People[k]
		st, ok := p.At(tr.T)
		if !ok {
			continue
		}
		sk := p.Skeleton(st)
		pt := PersonTruth{ID: k + 1, Name: p.Name, Kind: p.Kind, Height: p.Height, Posture: st.Posture,
			Ground: st.Ground, Speed: st.Speed}
		x0, y0, x1, y1 := math.Inf(1), math.Inf(1), math.Inf(-1), math.Inf(-1)
		grow := func(v Vec3, r float64) {
			x, y, d, ok := c.Project(v)
			if !ok {
				return
			}
			rx := c.PixelsPerMetre(d) * r / float64(c.Width)
			ry := c.PixelsPerMetre(d) * r / float64(c.Height)
			x0, x1, y0, y1 = math.Min(x0, x-rx), math.Max(x1, x+rx), math.Min(y0, y-ry), math.Max(y1, y+ry)
		}
		for _, v := range sk.KP {
			grow(v, sk.R)
		}
		grow(sk.Crown, 0)
		grow(sk.Head, sk.HeadR*1.1)
		for _, v := range sk.Soles {
			grow(v, 0)
		}
		pt.Box = [4]float64{x0, y0, x1, y1}
		pt.InView = x1 > 0 && x0 < 1 && y1 > 0 && y0 < 1
		// Visibility: the face (nose, eyes) shows when the person faces the camera, each
		// ear when that side does; the rest always (no occlusion by objects here).
		toCam := c.Pos.Sub(sk.Head)
		toCam.Z = 0
		toCam = toCam.Norm()
		facing := Vec3{st.Facing[0], st.Facing[1], 0}
		left := Vec3{-st.Facing[1], st.Facing[0], 0}
		for j, v := range sk.KP {
			x, y, _, ok := c.Project(v)
			vis := ok
			switch j {
			case detect.KpNose, detect.KpLeftEye, detect.KpRightEye:
				vis = vis && facing.Dot(toCam) > -0.2
			case detect.KpLeftEar:
				vis = vis && left.Dot(toCam) > -0.5
			case detect.KpRightEar:
				vis = vis && left.Dot(toCam) < 0.5
			}
			pt.KP[j] = TruthKP{X: x, Y: y, Visible: vis}
		}
		tr.People = append(tr.People, pt)
	}
	return tr
}

// Noise is how far from the truth the simulated detector is.
type Noise struct {
	Box   float64 // σ of each box edge, fraction of the image
	KP    float64 // σ of each keypoint, fraction of the image
	Miss  float64 // probability a person isn't detected in a frame
	Score [2]float64
}

// DefaultNoise is a detector roughly like YOLO on a 640-pixel input.
var DefaultNoise = Noise{Box: 0.003, KP: 0.004, Miss: 0.03, Score: [2]float64{0.7, 0.95}}

// Detections are frame i's people as a pose detector would report them: boxes and
// keypoints with noise, some missed, clipped to the image.
func (tr Truth) Detections(rng *rand.Rand, n Noise) []detect.Det {
	var dets []detect.Det
	for _, p := range tr.People {
		if !p.InView || rng.Float64() < n.Miss {
			continue
		}
		j := func(v, sd float64) float32 { return float32(v + rng.NormFloat64()*sd) }
		d := detect.Det{
			Class: 0, Label: "person",
			Score: float32(n.Score[0] + rng.Float64()*(n.Score[1]-n.Score[0])),
			X1:    clip(j(p.Box[0], n.Box)), Y1: clip(j(p.Box[1], n.Box)),
			X2: clip(j(p.Box[2], n.Box)), Y2: clip(j(p.Box[3], n.Box)),
		}
		d.Keypoints = make([]detect.Keypoint, 17)
		for k, kp := range p.KP {
			s := float32(0.75 + 0.2*rng.Float64())
			if !kp.Visible {
				s = float32(0.05 + 0.2*rng.Float64())
			}
			d.Keypoints[k] = detect.Keypoint{X: clip(j(kp.X, n.KP)), Y: clip(j(kp.Y, n.KP)), Score: s}
		}
		dets = append(dets, d)
	}
	return dets
}

func clip(v float32) float32 { return min(max(v, 0), 1) }
