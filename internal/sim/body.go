package sim

import (
	"fmt"
	"math"
	"time"
)

// Person walks along a path of waypoints, changing posture at each.
type Person struct {
	Name   string     `yaml:"name"`
	Kind   string     `yaml:"kind"`   // adult | child | toddler
	Height float64    `yaml:"height"` // standing height, metres
	Shirt  RGB        `yaml:"shirt"`
	Pants  RGB        `yaml:"pants"`
	Skin   RGB        `yaml:"skin"`
	Path   []Waypoint `yaml:"path"`

	body Body
}

// Waypoint: at time T the person is At, in Posture until the next waypoint. Between
// waypoints the position moves linearly.
type Waypoint struct {
	T       time.Duration `yaml:"t"`
	At      P2            `yaml:"at"`
	Posture Posture       `yaml:"posture"` // (stand)
}

// Posture is how a person holds their body.
type Posture string

const (
	Stand  Posture = "stand"
	Crouch Posture = "crouch"
	Sit    Posture = "sit"
	Crawl  Posture = "crawl"
)

// Body is a person's proportions, as fractions of the standing height.
type Body struct {
	Ankle, Shin, Thigh, Torso, Neck, HeadH, HeadW float64
	ShoulderW, HipW, UpperArm, Forearm, Limb      float64
}

// Bodies by kind: adult, a child about 6, a toddler about 1–2 (head about ¼ of the
// height, against ⅛ for an adult; shorter legs). Each row's ankle + shin + thigh + torso
// + neck + head adds up to 1. ShoulderW is between the shoulder joints (where pose
// keypoints are), narrower than the outer shoulders: head width / shoulder width is about
// 0.44 for an adult, 0.53 for a child, 0.65 for a toddler.
var Bodies = map[string]Body{
	"adult":   {Ankle: .04, Shin: .245, Thigh: .245, Torso: .30, Neck: .04, HeadH: .13, HeadW: .086, ShoulderW: .195, HipW: .11, UpperArm: .186, Forearm: .146, Limb: .035},
	"child":   {Ankle: .04, Shin: .21, Thigh: .22, Torso: .31, Neck: .04, HeadH: .18, HeadW: .12, ShoulderW: .225, HipW: .11, UpperArm: .17, Forearm: .14, Limb: .04},
	"toddler": {Ankle: .04, Shin: .17, Thigh: .19, Torso: .33, Neck: .03, HeadH: .24, HeadW: .15, ShoulderW: .23, HipW: .12, UpperArm: .15, Forearm: .13, Limb: .05},
}

func (p *Person) init() error {
	b, ok := Bodies[p.Kind]
	if !ok {
		return fmt.Errorf("kind %q, want adult, child or toddler", p.Kind)
	}
	p.body = b
	if p.Height <= 0 {
		return fmt.Errorf("no height")
	}
	if len(p.Path) == 0 {
		return fmt.Errorf("no path")
	}
	for i := range p.Path {
		if p.Path[i].Posture == "" {
			p.Path[i].Posture = Stand
		}
		if i > 0 && p.Path[i].T < p.Path[i-1].T {
			return fmt.Errorf("waypoint %d goes back in time", i)
		}
	}
	return nil
}

// State is where a person is at a time and how.
type State struct {
	Ground  P2
	Facing  P2 // unit direction they face
	Posture Posture
	Speed   float64 // m/s
	Phase   float64 // gait phase, radians
}

// At is the person's state at t seconds; ok is false before the first waypoint and after
// the last.
func (p *Person) At(t float64) (State, bool) {
	first, last := p.Path[0], p.Path[len(p.Path)-1]
	if t < first.T.Seconds() || t > last.T.Seconds() {
		return State{}, false
	}
	facing := P2{0, 1}
	dist := 0.0 // walked so far, for the gait
	for i := 0; i < len(p.Path)-1; i++ {
		a, b := p.Path[i], p.Path[i+1]
		dx, dy := b.At[0]-a.At[0], b.At[1]-a.At[1]
		seg := math.Hypot(dx, dy)
		if seg > 1e-6 {
			facing = P2{dx / seg, dy / seg}
		}
		t0, t1 := a.T.Seconds(), b.T.Seconds()
		if t > t1 {
			dist += seg
			continue
		}
		k := 0.0
		if t1 > t0 {
			k = (t - t0) / (t1 - t0)
		}
		speed := 0.0
		if t1 > t0 {
			speed = seg / (t1 - t0)
		}
		stride := 1.4 * (p.body.Thigh + p.body.Shin) * p.Height // one full gait cycle
		return State{
			Ground:  P2{a.At[0] + dx*k, a.At[1] + dy*k},
			Facing:  facing,
			Posture: a.Posture,
			Speed:   speed,
			Phase:   2 * math.Pi * (dist + seg*k) / stride,
		}, true
	}
	return State{Ground: last.At, Facing: facing, Posture: last.Posture}, true
}

// Skeleton is a person's 3D keypoints (COCO order) plus the points that bound the body.
type Skeleton struct {
	KP    [17]Vec3
	Crown Vec3    // top of the head
	Head  Vec3    // centre of the head
	Soles []Vec3  // points touching the ground
	R     float64 // limb radius, metres
	HeadR float64 // head radius, metres
}

// Skeleton builds the person's body in the scene for a state.
func (p *Person) Skeleton(s State) Skeleton {
	H, b := p.Height, p.body
	f := Vec3{s.Facing[0], s.Facing[1], 0}
	left := Vec3{-s.Facing[1], s.Facing[0], 0} // the person's left
	up := Vec3{0, 0, 1}
	g := Vec3{s.Ground[0], s.Ground[1], 0}
	at := func(fw, lf, z float64) Vec3 { return g.Add(f.Mul(fw)).Add(left.Mul(lf)).Add(up.Mul(z)) }

	var sk Skeleton
	sk.R, sk.HeadR = b.Limb*H, b.HeadW*H/2
	kp := &sk.KP
	var shoulderC, hipC Vec3
	var torsoLean float64 // radians forward
	switch s.Posture {
	case Crouch:
		ankleZ := b.Ankle * H
		for _, side := range []float64{1, -1} {
			lf := side * b.HipW * H / 2
			ankle := at(0, lf, ankleZ)
			knee := at(0.45*b.Shin*H, lf, ankleZ+0.85*b.Shin*H)
			hip := at(0.45*b.Shin*H-0.9*b.Thigh*H, lf, ankleZ+0.85*b.Shin*H+0.3*b.Thigh*H)
			setLeg(kp, side, hip, knee, ankle)
			sk.Soles = append(sk.Soles, at(0, lf, 0))
		}
		hipC = mid(kp[11], kp[12])
		torsoLean = 35 * math.Pi / 180
	case Sit:
		for _, side := range []float64{1, -1} {
			lf := side * b.HipW * H / 2
			hip := at(0, lf, 0.07*H)
			knee := hip.Add(f.Mul(0.9 * b.Thigh * H)).Add(up.Mul(0.35 * b.Thigh * H))
			ankle := at(0.9*b.Thigh*H+0.9*b.Shin*H, lf, b.Ankle*H)
			setLeg(kp, side, hip, knee, ankle)
			sk.Soles = append(sk.Soles, at(0, lf, 0), at(0.9*b.Thigh*H+0.9*b.Shin*H, lf, 0))
		}
		hipC = mid(kp[11], kp[12])
	case Crawl:
		// Hands and knees: thighs vertical, torso horizontal at hip height, arms vertical.
		hipZ := b.Thigh*H + 0.02
		half := b.Torso * H / 2
		for _, side := range []float64{1, -1} {
			lf := side * b.HipW * H / 2
			swing := 0.12 * b.Thigh * H * math.Sin(s.Phase+side*math.Pi/2)
			hip := at(-half, lf, hipZ)
			knee := at(-half+swing, lf, 0.03)
			ankle := at(-half+swing-b.Shin*H, lf, b.Ankle*H*0.7)
			setLeg(kp, side, hip, knee, ankle)
			sk.Soles = append(sk.Soles, at(-half+swing, lf, 0), at(-half+swing-b.Shin*H, lf, 0))
		}
		hipC = mid(kp[11], kp[12])
		shoulderC = at(half, 0, hipZ+0.02)
		for _, side := range []float64{1, -1} {
			lf := side * b.ShoulderW * H / 2
			swing := 0.12 * b.Thigh * H * math.Sin(s.Phase-side*math.Pi/2)
			sh := at(half, lf, hipZ+0.02)
			el := at(half+swing/2, lf, (hipZ+0.02)/2)
			wr := at(half+swing, lf, 0.03)
			setArm(kp, side, sh, el, wr)
			sk.Soles = append(sk.Soles, at(half+swing, lf, 0))
		}
		neck := shoulderC.Add(f.Mul(b.Neck * H)).Add(up.Mul(b.Neck * H))
		head := neck.Add(f.Mul(b.HeadH * H / 2)).Add(up.Mul(b.HeadH * H * 0.25))
		setHead(&sk, kp, head, f, left, up, b, H)
		sk.Crown = head.Add(up.Mul(b.HeadH * H / 2))
		return sk
	default: // stand, walking when moving
		amp := 0.0
		if s.Speed > 0.05 {
			amp = math.Min(0.45, 0.25+0.1*s.Speed)
		}
		legLen := (b.Thigh + b.Shin) * H
		hipZ := b.Ankle*H + legLen*math.Cos(amp)
		for _, side := range []float64{1, -1} {
			lf := side * b.HipW * H / 2
			th := side * amp * math.Sin(s.Phase)
			hip := at(0, lf, hipZ)
			knee := hip.Add(f.Mul(math.Sin(th) * b.Thigh * H)).Sub(up.Mul(math.Cos(th) * b.Thigh * H))
			ankle := knee.Add(f.Mul(math.Sin(th) * b.Shin * H)).Sub(up.Mul(math.Cos(th) * b.Shin * H))
			setLeg(kp, side, hip, knee, ankle)
			sk.Soles = append(sk.Soles, Vec3{ankle.X, ankle.Y, 0})
		}
		hipC = mid(kp[11], kp[12])
	}

	// Torso, arms and head above the hips (stand, crouch, sit).
	torsoDir := f.Mul(math.Sin(torsoLean)).Add(up.Mul(math.Cos(torsoLean)))
	shoulderC = hipC.Add(torsoDir.Mul(b.Torso * H))
	armSwing := 0.0
	if s.Posture == Stand && s.Speed > 0.05 {
		armSwing = 0.35
	}
	for _, side := range []float64{1, -1} {
		lf := side * b.ShoulderW * H / 2
		sh := shoulderC.Add(left.Mul(lf))
		th := -side * armSwing * math.Sin(s.Phase)
		down := f.Mul(math.Sin(th)).Sub(up.Mul(math.Cos(th)))
		el := sh.Add(down.Mul(b.UpperArm * H)).Add(left.Mul(side * 0.02 * H))
		wr := el.Add(down.Mul(b.Forearm * H)).Add(f.Mul(0.02 * H))
		if s.Posture == Crouch {
			wr = el.Add(f.Mul(b.Forearm * H * 0.8)).Sub(up.Mul(b.Forearm * H * 0.5))
		}
		setArm(kp, side, sh, el, wr)
	}
	neck := shoulderC.Add(torsoDir.Mul(b.Neck * H))
	head := neck.Add(torsoDir.Mul(b.HeadH * H / 2))
	setHead(&sk, kp, head, f, left, up, b, H)
	sk.Crown = head.Add(torsoDir.Mul(b.HeadH * H / 2))
	return sk
}

func mid(a, b Vec3) Vec3 { return a.Add(b).Mul(0.5) }

// setLeg places a leg: side +1 is the person's left (COCO 11, 13, 15), −1 the right.
func setLeg(kp *[17]Vec3, side float64, hip, knee, ankle Vec3) {
	if side > 0 {
		kp[11], kp[13], kp[15] = hip, knee, ankle
	} else {
		kp[12], kp[14], kp[16] = hip, knee, ankle
	}
}

func setArm(kp *[17]Vec3, side float64, sh, el, wr Vec3) {
	if side > 0 {
		kp[5], kp[7], kp[9] = sh, el, wr
	} else {
		kp[6], kp[8], kp[10] = sh, el, wr
	}
}

func setHead(sk *Skeleton, kp *[17]Vec3, head, f, left, up Vec3, b Body, H float64) {
	sk.Head = head
	w := b.HeadW * H
	kp[0] = head.Add(f.Mul(w * 0.5))                                                        // nose
	kp[1] = head.Add(f.Mul(w * 0.42)).Add(left.Mul(w * 0.2)).Add(up.Mul(0.1 * b.HeadH * H)) // left eye
	kp[2] = head.Add(f.Mul(w * 0.42)).Sub(left.Mul(w * 0.2)).Add(up.Mul(0.1 * b.HeadH * H)) // right eye
	kp[3] = head.Add(left.Mul(w * 0.5))                                                     // left ear
	kp[4] = head.Sub(left.Mul(w * 0.5))                                                     // right ear
}
