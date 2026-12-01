// Package person reads a person's posture and, over the life of a track, whether they are
// a child or an adult.
//
// Per frame, Observe turns the measured height (when the camera is calibrated for heights)
// and the pose keypoints (when there is a pose model) into a posture and evidence:
//
//   - height, only while standing: under ~1.3 m is a child, over ~1.5 m an adult;
//   - legs against torso, only while standing: about 1.1 for a toddler, 1.4 for a
//     child, 1.55 or more for an adult (scale-free: works without calibration);
//   - head width against shoulder width (both ears visible): about 0.65 for a toddler,
//     0.53 for a child, 0.44 for an adult;
//   - crawling (torso horizontal, low): weak evidence of a small child, only for tracks
//     never measured standing.
//
// Without keypoints (no pose model, or it missed the person) the box alone tells: a narrow
// box is someone standing, and gives its height; anything else gives nothing. Height does
// most of the work; keypoints add a faster decision for people whose box can't be measured
// yet (cut by the frame) and the postures that have no height (crawling, sitting).
//
// A crouching or sitting adult gives no height or leg evidence, so kneeling at the pool
// doesn't turn an adult into a child. Class accumulates the evidence as log-odds over the
// track, so one noisy frame can't flip it, and the answer stays with the track while
// the person sits down or turns away.
package person

import (
	"math"

	"github.com/eduardpaul/goculus/internal/detect"
)

// Posture is how a person holds their body.
type Posture string

const (
	Unknown  Posture = ""
	Standing Posture = "standing"
	Crouched Posture = "crouching" // knees bent: crouching, kneeling, squatting
	Sitting  Posture = "sitting"
	Lying    Posture = "lying" // torso horizontal: crawling, lying down
)

// Class is the decision so far.
type Class string

const (
	Undecided Class = ""
	Child     Class = "child"
	Adult     Class = "adult"
)

// minConf is the keypoint score above which a keypoint counts as seen.
const minConf = 0.3

// Observation is what one frame says about a person.
type Observation struct {
	Posture   Posture
	Height    float64 // metres, standing only (0: unknown)
	LegTorso  float64 // standing only (0: unknown)
	HeadRatio float64 // head width / shoulder width (0: unknown)
}

type pt struct{ x, y float64 }

func (a pt) sub(b pt) pt  { return pt{a.x - b.x, a.y - b.y} }
func (a pt) len() float64 { return math.Hypot(a.x, a.y) }
func midp(a, b pt) pt     { return pt{(a.x + b.x) / 2, (a.y + b.y) / 2} }
func angle(a, b, c pt) float64 { // at b, degrees
	u, v := a.sub(b), c.sub(b)
	d := (u.x*v.x + u.y*v.y) / (u.len()*v.len() + 1e-12)
	return math.Acos(max(-1, min(1, d))) * 180 / math.Pi
}

// Observe reads one frame's detection: its keypoints and box (camera coordinates,
// normalized). aspect is the image's width/height. height is the measured standing height
// for this box, or 0 if the camera has no height calibration (it is used only when the
// posture is standing). Without keypoints showing the torso, the box alone is read.
func Observe(d detect.Det, aspect, height float64) Observation {
	if o, ok := observePose(d, aspect, height); ok {
		return o
	}
	return observeBox(d, aspect, height)
}

// standingBox is the widest box (width/height, in pixels) read as someone standing when
// there are no keypoints: walking people are 0.25–0.45; crouching, sitting and crawling
// are wider.
const standingBox = 0.5

// observeBox reads a box without keypoints: standing, with its height, when it's narrow;
// nothing otherwise (a wide box may be a crouch, a crawl, or two people).
func observeBox(d detect.Det, aspect, height float64) Observation {
	var o Observation
	h := float64(d.Y2 - d.Y1)
	if h <= 0 || height <= 0 {
		return o
	}
	if float64(d.X2-d.X1)*aspect/h < standingBox {
		o.Posture, o.Height = Standing, height
	}
	return o
}

// observePose reads the keypoints; ok is false when they don't show the torso.
func observePose(d detect.Det, aspect, height float64) (Observation, bool) {
	var o Observation
	kps := d.Keypoints
	if len(kps) < detect.NumKeypoints {
		return o, false
	}
	p := func(i int) (pt, bool) {
		k := kps[i]
		return pt{float64(k.X) * aspect, float64(k.Y)}, k.Score >= minConf
	}
	ls, ok1 := p(detect.KpLeftShoulder)
	rs, ok2 := p(detect.KpRightShoulder)
	lh, ok3 := p(detect.KpLeftHip)
	rh, ok4 := p(detect.KpRightHip)
	if !ok1 || !ok2 || !ok3 || !ok4 {
		return o, false
	}
	sh, hip := midp(ls, rs), midp(lh, rh)
	torso := hip.sub(sh)
	torsoLen := torso.len()
	if torsoLen < 1e-6 {
		return o, false
	}
	// Torso far from vertical (or upside down in the image): lying or crawling.
	if torso.y <= 0 || math.Atan2(math.Abs(torso.x), torso.y)*180/math.Pi > 55 {
		o.Posture = Lying
	} else {
		boxAspect := float64(d.X2-d.X1) * aspect / max(float64(d.Y2-d.Y1), 1e-6)
		o.Posture = legPosture(p, hip, torsoLen, boxAspect, &o)
	}
	if o.Posture == Standing && height > 0 {
		o.Height = height
	}
	le, ok5 := p(detect.KpLeftEar)
	re, ok6 := p(detect.KpRightEar)
	if sw := ls.sub(rs).len(); ok5 && ok6 && sw > 0.35*torsoLen {
		o.HeadRatio = le.sub(re).len() / sw
	}
	return o, true
}

// minLeg is the leg length (hip to ankle, fraction of the image height) below which knee
// angles are noise: keypoints are a few pixels off, and a thigh of 7 px can't show a bend.
const minLeg = 0.07

// legPosture tells standing, crouching and sitting apart from the knees, the ankles and
// the box's shape (a crouch is wide, standing is narrow). Doubtful frames are Unknown: they
// give no evidence, rather than wrong evidence.
func legPosture(p func(int) (pt, bool), hip pt, torsoLen, boxAspect float64, o *Observation) Posture {
	lk, ok1 := p(detect.KpLeftKnee)
	rk, ok2 := p(detect.KpRightKnee)
	la, ok3 := p(detect.KpLeftAnkle)
	ra, ok4 := p(detect.KpRightAnkle)
	if !ok3 || !ok4 {
		return Unknown
	}
	ankle := midp(la, ra)
	legRatio := (ankle.y - hip.y) / torsoLen
	knee := 180.0
	if ok1 && ok2 && ankle.y-hip.y > minLeg {
		lh, _ := p(detect.KpLeftHip)
		rh, _ := p(detect.KpRightHip)
		knee = (angle(lh, lk, la) + angle(rh, rk, ra)) / 2
	}
	switch {
	case knee < 130 || (legRatio < 0.75 && boxAspect > 0.55):
		return Crouched
	case legRatio > 0.85 && knee >= 150 && boxAspect < 0.65:
		o.LegTorso = legRatio
		return Standing
	case legRatio < 0.5:
		return Sitting
	default:
		return Unknown
	}
}

// Evidence weights per frame (log-odds units per frame at full strength).
const (
	wHeight   = 0.5
	wLegTorso = 0.3
	wHead     = 0.2
	wLying    = 0.15
	maxOdds   = 8.0
	minFrames = 5 // frames with evidence before deciding
)

// postureWindow is how many recent known postures Posture looks at.
const postureWindow = 7

// Once a track has stood for heightFrames frames, its standing height is a ceiling:
// people don't shrink. A "standing" frame more than shrinkRatio shorter is a crouch seen
// from the front (the knee bend doesn't show); one more than trustRatio shorter is a
// partial bend. Neither gives evidence nor moves the estimate, so a long crouch can't drag
// the height down frame by frame. Without this, an adult kneeling at the pool reads as a
// child standing.
const (
	heightFrames = 8
	shrinkRatio  = 0.8
	trustRatio   = 0.9
)

// Tracker accumulates a track's evidence.
type Tracker struct {
	odds     float64
	frames   int       // frames that gave evidence
	height   float64   // smoothed standing height (0: none yet)
	heightN  int       // standing heights seen
	postures []Posture // recent known postures
}

// Add takes one frame's observation.
func (t *Tracker) Add(o Observation) {
	if o.Height > 0 && t.heightN >= heightFrames {
		switch {
		case o.Height < shrinkRatio*t.height:
			o.Posture, o.Height, o.LegTorso = Crouched, 0, 0
		case o.Height < trustRatio*t.height:
			o.Height, o.LegTorso = 0, 0
		}
	}
	if o.Posture != Unknown {
		t.postures = append(t.postures, o.Posture)
		if len(t.postures) > postureWindow {
			t.postures = t.postures[1:]
		}
	}
	var e float64
	seen := false
	if o.Height > 0 {
		t.height = smooth(t.height, o.Height, 0.2)
		t.heightN++
		e += wHeight * clamp((1.4-o.Height)/0.15)
		seen = true
	}
	if o.LegTorso > 0 {
		e += wLegTorso * clamp((1.33-o.LegTorso)/0.15)
		seen = true
	}
	if o.HeadRatio > 0 {
		e += wHead * clamp((o.HeadRatio-0.49)/0.06)
		seen = true
	}
	// Crawling is weak evidence, for tracks never measured standing (a baby on the lawn).
	// Once a standing height is established it is the better cue: an adult bending over
	// (a leaning torso reads as lying) mustn't drift towards child frame by frame.
	if o.Posture == Lying && t.heightN < heightFrames {
		e += wLying
		seen = true
	}
	if seen {
		t.frames++
		t.odds = max(-maxOdds, min(maxOdds, t.odds+e))
	}
}

// Clone is a copy that evolves on its own (for a track that continues another).
func (t *Tracker) Clone() *Tracker {
	c := *t
	c.postures = append([]Posture(nil), t.postures...)
	return &c
}

// Score is the probability so far that the person is a child (0.5: no idea).
func (t *Tracker) Score() float64 { return 1 / (1 + math.Exp(-t.odds)) }

// Class is the decision: child above 0.7, adult below 0.3, after enough evidence.
func (t *Tracker) Class() Class {
	switch {
	case t.frames < minFrames:
		return Undecided
	case t.Score() >= 0.7:
		return Child
	case t.Score() <= 0.3:
		return Adult
	default:
		return Undecided
	}
}

// Posture is the most common of the recent known postures (Unknown if none).
func (t *Tracker) Posture() Posture {
	count := map[Posture]int{}
	best := Unknown
	for _, p := range t.postures {
		count[p]++
		if count[p] > count[best] || best == Unknown {
			best = p
		}
	}
	return best
}

// Height is the smoothed standing height in metres (0 if never measured).
func (t *Tracker) Height() float64 { return t.height }

func smooth(prev, v, k float64) float64 {
	if prev == 0 {
		return v
	}
	return prev + k*(v-prev)
}

func clamp(v float64) float64 { return max(-1, min(1, v)) }
