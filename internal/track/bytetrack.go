// Package track gives detections stable IDs across frames (ByteTrack).
//
// The detector answers "what is in this frame"; it has no memory. The tracker links each
// frame's detections to the objects already known, so a person keeps the same ID while
// they walk through the image, survives a frame or two where the detector misses them,
// and only counts as gone after MaxLost.
//
// ByteTrack (Zhang et al., 2022), as in the reference implementation and Ultralytics:
//  1. Predict every known track one step with its Kalman filter.
//  2. Match tracks to high-score detections (≥ High) by IoU, fused with the score.
//  3. Match the tracks still unmatched to the low-score detections (Low–High) by IoU. A
//     half-hidden person scores low; this keeps their track instead of losing it. Low
//     detections never start tracks.
//  4. Tracks still unmatched become lost; lost tracks older than MaxLost end.
//  5. Leftover high detections match tracks seen only once (unconfirmed). A match
//     confirms the track; it gets its ID and a Started event. Unmatched unconfirmed tracks
//     are dropped silently (a one-frame false positive never gets an ID).
//  6. Leftover high detections with score ≥ StartScore start unconfirmed tracks.
//  7. A tracked and a lost track covering the same box: the younger one is dropped.
//
// Differences from the reference: IDs are given at confirmation (so they don't skip),
// time is real (frame steps from timestamps, MaxLost as a duration), with SameClass a
// track only matches detections of its own class, a Mahalanobis gate on position keeps a
// still object's track from jumping to something passing in front (Gate), and boxes cut
// off from below by something closer are anchored on their top edge (Occlusion). See
// docs/main.md, Tracking.
package track

import (
	"math"
	"time"

	"github.com/eduardpaul/goculus/internal/detect"
)

// Config tunes the tracker; DefaultConfig gives ByteTrack's values.
type Config struct {
	High       float32 // detections at or above this are "high" (0.5)
	Low        float32 // below this they are ignored (0.1)
	StartScore float32 // a high detection starts a track at or above this (0.6)

	// Matching limits, as IoU distance (1 − IoU, fused with the score where noted).
	Match1   float64 // tracks ↔ high detections, fused (0.8)
	Match2   float64 // remaining tracks ↔ low detections (0.5)
	MatchNew float64 // unconfirmed ↔ remaining high detections, fused (0.7)
	Dup      float64 // Tracked vs Lost duplicates (0.15)

	FuseScore bool          // distance = 1 − IoU·score in Match1/MatchNew (true)
	SameClass bool          // a track only matches its own class (true)
	MaxLost   time.Duration // how long a Lost track waits to be found again (3 s)
	FrameDur  time.Duration // nominal time between frames (1/fps): the Kalman step

	WPos, WVel float64 // Kalman noise weights (1/20, 1/80)

	// Aspect is the camera's width/height. Boxes come normalized (x in widths, y in
	// heights); the tracker works with x scaled by Aspect so both axes share one unit and
	// the Kalman noise (relative to the box height) means the same in x and y. 0 = 1.
	Aspect float64
	// Gate rejects a match whose box centre is too far from the track's prediction:
	// squared Mahalanobis distance on (cx, cy) above Gate (chi² with 2 degrees of freedom:
	// 5.99 = 95 %, 9.21 = 99 %). A track that has been still for long is certain of its
	// place, so an object passing in front can't take it over. 0 = off (as ByteTrack).
	// (9.21)
	Gate float64
	// GateSlack widens the gate, per class, by a position uncertainty of GateSlack × the
	// box height, on top of the Kalman filter's. A track that stood still is sure of its
	// place to a few pixels, and a person who starts walking or running leaves that in one
	// frame: at 5 fps a child breaking into a run moves ~0.4 of their height. A car can't
	// (its first frame moves it centimetres) and a parked car must not reach for boxes
	// passing in front, so vehicles get none. (person and animals 0.15)
	GateSlack map[int]float64
	// GateFloor is an absolute position std (in image heights) added to the gate, and the
	// box-size tolerance of FarMatch. The Kalman noise is relative to the box's height,
	// while a detector's jitter is a few pixels whatever the size: without a floor a
	// toddler 15 px tall far across the lawn jitters out of their own gate. (0.005)
	GateFloor float64
	// FarMatch: tracks and high detections left unmatched by IoU get a second chance by
	// foot distance, relative to the track's height, below FarMatch (within the gate).
	// Fast movers (a running child at 5 fps moves more than its width per frame) don't
	// overlap from frame to frame. 0 = off. (0.8)
	FarMatch float64
	// Occlusion: when something closer covers the bottom of an object (another
	// detection overlaps it, reaches lower in the image and spans its bottom edge) and
	// its box has shrunk, the bottom edge isn't the object's: the tracker keeps the
	// track's size and anchors the box on the visible top edge. Without it, a parked car
	// that a passing car hides from below seems to rise, its track learns that motion,
	// drifts away while lost, and the car comes back with a new ID. (true)
	Occlusion bool
	// MaxOccluded: how long a track may stay anchored. Real occlusions by something
	// passing are short; a box that keeps looking covered and shrunk for longer is the
	// object's real size (a big box in the foreground covers the bottoms of many boxes
	// behind it without hiding anything). (3 s)
	MaxOccluded time.Duration
}

// Agile is the classes that start, stop and turn within a frame: people and animals.
var Agile = []string{"person", "bird", "cat", "dog", "horse", "sheep", "cow"}

// AgileSlack is a GateSlack map giving v to the Agile classes.
func AgileSlack(v float64) map[int]float64 {
	m := map[int]float64{}
	for _, l := range Agile {
		m[detect.ClassID(l)] = v
	}
	return m
}

// DefaultConfig is ByteTrack's defaults for fps frames per second, plus the position gate
// and occlusion handling. The velocity noise is higher than the reference (1/80 instead of
// 1/160): it was tuned at 30 fps, and at 5 fps objects change speed more between frames.
// On 25 minutes of a street camera (four parked cars, cars and people passing), gate and
// occlusion together kept every parked car's ID; without them, 2–3 IDs switched.
func DefaultConfig(fps float64) Config {
	if fps <= 0 {
		fps = 5
	}
	return Config{
		High: 0.5, Low: 0.1, StartScore: 0.6,
		Match1: 0.8, Match2: 0.5, MatchNew: 0.7, Dup: 0.15,
		FuseScore: true, SameClass: true,
		MaxLost:  3 * time.Second,
		FrameDur: time.Duration(float64(time.Second) / fps),
		WPos:     1.0 / 20, WVel: 1.0 / 80,
		Gate:      9.21,
		GateSlack: AgileSlack(0.15),
		GateFloor: 0.005,
		FarMatch:  0.8,
		Occlusion: true, MaxOccluded: 3 * time.Second,
	}
}

// State is where a track stands after the latest frame.
type State int

const (
	StateUnknown State = iota // zero value; never in a Result
	StateTracked              // matched in the latest frame
	StateLost                 // not matched lately; its box is the Kalman prediction
)

func (s State) String() string {
	switch s {
	case StateTracked:
		return "tracked"
	case StateLost:
		return "lost"
	default:
		return "unknown"
	}
}

// Track is one object. Box is the Kalman-smoothed box (normalized camera coordinates);
// Box.Score is the score of the last matched detection.
type Track struct {
	ID     int
	Class  int
	Label  string
	Box    detect.Det
	State  State
	First  time.Time // first detection
	Last   time.Time // last matched detection
	Hits   int       // matched detections
	VX, VY float32   // velocity of the box centre, image widths/heights per second
	// Occluded: the last matched detection was covered from below (see
	// Config.Occlusion), so the box's bottom, and the foot point, are estimated.
	Occluded bool
	// Keypoints of the last matched detection (pose models; nil otherwise), camera
	// coordinates.
	Keypoints []detect.Keypoint
}

// Result of one Update. Tracks are the confirmed tracks after this frame, Tracked first.
// Started are tracks confirmed in this frame; Ended are tracks that expired in it.
type Result struct {
	Tracks  []Track
	Started []Track
	Ended   []Track
}

type strack struct {
	Track
	ks        kstate
	confirmed bool
	// size (a, h) of the last detection that wasn't covered from below: the size a
	// covered detection is anchored with (not the Kalman's, which carries its own
	// growth along and would confirm it).
	fullA, fullH float64
	// occludedSince: when the current run of anchored updates began (zero if none).
	occludedSince time.Time
}

// Tracker follows the objects of one camera. It is not safe for concurrent use: feed it
// one camera's frames, in order, from one goroutine.
type Tracker struct {
	cfg     Config
	kf      kalman
	tracked []*strack // StateTracked, confirmed or not
	lost    []*strack // StateLost, always confirmed
	nextID  int
	last    time.Time
	now     time.Time // the frame being processed
	frames  int
}

// New makes a tracker; IDs start at 1.
func New(cfg Config) *Tracker {
	return &Tracker{cfg: cfg, kf: kalman{wPos: cfg.WPos, wVel: cfg.WVel}, nextID: 1}
}

// Update takes one frame's detections (any score; below Low they're ignored) at time ts.
func (t *Tracker) Update(dets []detect.Det, ts time.Time) Result {
	t.frames++
	t.now = ts
	high, low := t.split(dets)
	pool, unconfirmed := t.predict(t.step(ts))

	u := update{ts: ts}
	uPool, uHigh := t.matchHigh(&u, pool, high)
	uPool, uHigh = t.matchFar(&u, pool, uPool, high, uHigh)
	t.matchLow(&u, pool, uPool, low)
	t.confirmOrStart(&u, unconfirmed, pick(high, uHigh))
	t.expire(&u)
	u.tracked, u.lost = t.dedup(u.tracked, u.lost)
	t.tracked, t.lost = u.tracked, u.lost
	return t.publish(u.res)
}

// update is what one Update builds before it replaces the tracker's lists.
type update struct {
	ts      time.Time
	res     Result
	tracked []*strack
	lost    []*strack
}

// step is how many nominal frames passed since the last Update (1 on the first).
func (t *Tracker) step(ts time.Time) float64 {
	steps := 1.0
	if !t.last.IsZero() && t.cfg.FrameDur > 0 {
		steps = ts.Sub(t.last).Seconds() / t.cfg.FrameDur.Seconds()
		steps = min(max(steps, 0), 100)
	}
	t.last = ts
	return steps
}

// obs is a detection in tracker space, and whether something closer covers its bottom.
type obs struct {
	detect.Det
	covered bool
}

// split converts detections to tracker space, marks those covered from below, and sorts
// them into high and low.
func (t *Tracker) split(dets []detect.Det) (high, low []obs) {
	all := make([]detect.Det, 0, len(dets))
	for _, d := range dets {
		if d.Score >= t.cfg.Low {
			all = append(all, t.toInternal(d))
		}
	}
	for i, d := range all {
		o := obs{Det: d, covered: t.cfg.Occlusion && coveredFromBelow(i, all)}
		if d.Score >= t.cfg.High {
			high = append(high, o)
		} else {
			low = append(low, o)
		}
	}
	return high, low
}

// coveredFromBelow tells whether another detection hides the bottom of all[i]: it
// overlaps at least a tenth of its width, reaches lower in the image (it is closer to the
// camera) and spans its bottom edge, or starts right at it (a box cut off by an object
// ends where that object's top is).
func coveredFromBelow(i int, all []detect.Det) bool {
	d := all[i]
	w := d.X2 - d.X1
	for j, o := range all {
		if j == i {
			continue
		}
		overlap := min(d.X2, o.X2) - max(d.X1, o.X1)
		if overlap >= 0.1*w && o.Y2 > d.Y2+0.01 && o.Y1 < d.Y2+0.02 {
			return true
		}
	}
	return false
}

// predict moves confirmed and lost tracks one step; unconfirmed ones (seen once) aren't
// predicted, as in ByteTrack.
func (t *Tracker) predict(steps float64) (pool, unconfirmed []*strack) {
	for _, s := range t.tracked {
		if s.confirmed {
			pool = append(pool, s)
		} else {
			unconfirmed = append(unconfirmed, s)
		}
	}
	pool = append(pool, t.lost...)
	for _, s := range pool {
		if s.State != StateTracked {
			s.ks.mean[7] = 0 // a lost box keeps its size
		}
		t.kf.predict(&s.ks, steps)
	}
	return pool, unconfirmed
}

// matchHigh is step 1: known tracks ↔ high detections. It returns what's left of both.
func (t *Tracker) matchHigh(u *update, pool []*strack, high []obs) (uPool, uHigh []int) {
	m, uPool, uHigh := linearAssignment(t.dist(pool, high, t.cfg.FuseScore), len(high), t.cfg.Match1)
	for _, p := range m {
		t.apply(pool[p[0]], high[p[1]], u.ts)
		u.tracked = append(u.tracked, pool[p[0]])
	}
	return uPool, uHigh
}

// matchFar is step 1b: tracks and high detections IoU left unmatched, by foot distance
// relative to the track's height (Config.FarMatch), within the gate. It returns what's left.
func (t *Tracker) matchFar(u *update, pool []*strack, uPool []int, high []obs, uHigh []int) ([]int, []int) {
	if t.cfg.FarMatch <= 0 || len(uPool) == 0 || len(uHigh) == 0 {
		return uPool, uHigh
	}
	// Lost tracks only for agile classes (one missed detection of someone walking): a lost
	// track's gate has grown while it was hidden, and a parked car behind a passing one
	// would grab the passer's box.
	var tracks []*strack
	var idx []int
	for _, k := range uPool {
		if s := pool[k]; s.State == StateTracked || t.cfg.GateSlack[s.Class] > 0 {
			tracks, idx = append(tracks, pool[k]), append(idx, k)
		}
	}
	if len(tracks) == 0 {
		return uPool, uHigh
	}
	dets := pick(high, uHigh)
	m, _, uD := linearAssignment(t.footDist(tracks, dets), len(dets), t.cfg.FarMatch)
	matched := map[int]bool{}
	for _, p := range m {
		t.apply(tracks[p[0]], dets[p[1]], u.ts)
		u.tracked = append(u.tracked, tracks[p[0]])
		matched[idx[p[0]]] = true
	}
	var restPool []int
	for _, k := range uPool {
		if !matched[k] {
			restPool = append(restPool, k)
		}
	}
	restHigh := make([]int, len(uD))
	for i, k := range uD {
		restHigh[i] = uHigh[k]
	}
	return restPool, restHigh
}

// farSize is how much a box's height may change between frames for matchFar.
const farSize = 1.5

// footDist is the cost matrix of matchFar: foot distance / track height, 1e9 when the
// class differs or the gate refuses.
func (t *Tracker) footDist(tracks []*strack, dets []obs) [][]float64 {
	c := make([][]float64, len(tracks))
	for i, s := range tracks {
		c[i] = make([]float64, len(dets))
		tb := kBox(s)
		h := float64(tb.Y2 - tb.Y1)
		for j, d := range dets {
			// Something moving fast keeps its size from one frame to the next; a fragment
			// (a box cut by an overlap) doesn't.
			tol := 3 * t.cfg.GateFloor
			if dh := float64(d.Y2 - d.Y1); (t.cfg.SameClass && s.Class != d.Class) || h <= 0 || dh < h/farSize-tol || dh > h*farSize+tol {
				c[i][j] = 1e9
				continue
			}
			if t.cfg.Gate > 0 {
				if z, _ := t.measure(s, d); t.kf.poseGate(&s.ks, z, t.cfg.GateSlack[s.Class], t.cfg.GateFloor) > t.cfg.Gate {
					c[i][j] = 1e9
					continue
				}
			}
			tx, ty := float64(tb.X1+tb.X2)/2, float64(tb.Y2)
			dx, dy := float64(d.X1+d.X2)/2, float64(d.Y2)
			c[i][j] = math.Hypot(tx-dx, ty-dy) / h
		}
	}
	return c
}

// matchLow is step 2: tracks still unmatched (and tracked until now) ↔ low detections.
// Tracks left over become lost.
func (t *Tracker) matchLow(u *update, pool []*strack, uPool []int, low []obs) {
	var rest []*strack
	for _, i := range uPool {
		if pool[i].State == StateTracked {
			rest = append(rest, pool[i])
		}
	}
	m, uRest, _ := linearAssignment(t.dist(rest, low, false), len(low), t.cfg.Match2)
	for _, p := range m {
		t.apply(rest[p[0]], low[p[1]], u.ts)
		u.tracked = append(u.tracked, rest[p[0]])
	}
	for _, i := range uRest {
		rest[i].State = StateLost
	}
	for _, i := range uPool {
		if s := pool[i]; s.State == StateLost {
			u.lost = append(u.lost, s)
		}
	}
}

// confirmOrStart is steps 3 and 4: tracks seen once ↔ the high detections left (a match
// confirms them), then new tracks from what remains. On the very first frame new tracks
// are confirmed at once, as in ByteTrack.
func (t *Tracker) confirmOrStart(u *update, unconfirmed []*strack, left []obs) {
	m, uUnc, uLeft := linearAssignment(t.dist(unconfirmed, left, t.cfg.FuseScore), len(left), t.cfg.MatchNew)
	if t.cfg.FarMatch > 0 && len(uUnc) > 0 && len(uLeft) > 0 { // fast movers: a second chance
		rest := make([]*strack, len(uUnc))
		for i, k := range uUnc {
			rest[i] = unconfirmed[k]
		}
		restDets := pick(left, uLeft)
		fm, _, fLeft := linearAssignment(t.footDist(rest, restDets), len(restDets), t.cfg.FarMatch)
		for _, p := range fm {
			m = append(m, [2]int{uUnc[p[0]], uLeft[p[1]]})
		}
		kept := make([]int, len(fLeft))
		for i, k := range fLeft {
			kept[i] = uLeft[k]
		}
		uLeft = kept
	}
	for _, p := range m {
		s := unconfirmed[p[0]]
		t.apply(s, left[p[1]], u.ts)
		t.confirm(s)
		t.refresh(s)
		u.res.Started = append(u.res.Started, s.Track)
		u.tracked = append(u.tracked, s)
	}
	for _, j := range uLeft {
		d := left[j]
		if d.Score < t.cfg.StartScore {
			continue
		}
		z := xyah(d.Det)
		s := &strack{ks: t.kf.initiate(z), fullA: z[2], fullH: z[3]}
		s.Class, s.Label = d.Class, d.Label
		s.First, s.Last, s.Hits = u.ts, u.ts, 1
		s.State = StateTracked
		s.Box = d.Det // a new track's box is the detection as it is: not occluded
		s.Keypoints = d.Keypoints
		if t.frames == 1 {
			t.confirm(s)
			t.refresh(s)
			u.res.Started = append(u.res.Started, s.Track)
		}
		u.tracked = append(u.tracked, s)
	}
}

// expire is step 5: lost tracks older than MaxLost end.
func (t *Tracker) expire(u *update) {
	kept := u.lost[:0]
	for _, s := range u.lost {
		if u.ts.Sub(s.Last) > t.cfg.MaxLost {
			t.refresh(s)
			u.res.Ended = append(u.res.Ended, s.Track)
			continue
		}
		kept = append(kept, s)
	}
	u.lost = kept
}

// publish fills res.Tracks with the confirmed tracks, tracked first.
func (t *Tracker) publish(res Result) Result {
	for _, s := range t.tracked {
		if s.confirmed {
			t.refresh(s)
			res.Tracks = append(res.Tracks, s.Track)
		}
	}
	for _, s := range t.lost {
		t.refresh(s)
		res.Tracks = append(res.Tracks, s.Track)
	}
	return res
}

func pick(dets []obs, idx []int) []obs {
	out := make([]obs, 0, len(idx))
	for _, j := range idx {
		out = append(out, dets[j])
	}
	return out
}

func (t *Tracker) confirm(s *strack) {
	s.confirmed = true
	s.ID = t.nextID
	t.nextID++
}

// apply updates a track with its matched detection.
func (t *Tracker) apply(s *strack, d obs, ts time.Time) {
	z, occluded := t.measure(s, d)
	t.kf.update(&s.ks, z)
	if occluded {
		s.ks.mean[6], s.ks.mean[7] = 0, 0 // the size is assumed, not seen: no size change
		if s.occludedSince.IsZero() {
			s.occludedSince = ts
		}
	} else {
		s.fullA, s.fullH = z[2], z[3]
		s.occludedSince = time.Time{}
	}
	s.State = StateTracked
	s.Occluded = occluded
	s.Keypoints = d.Keypoints
	s.Last = ts
	s.Hits++
	s.Box.Score = d.Score
}

// measure is the box a detection says the track is at, as (cx, cy, a, h). A detection
// covered from below that is clearly shorter than the object last seen whole (its bottom
// is the covering object's, not its own) only tells where the object's top and centre x
// are: the box keeps that last whole size and hangs from the detection's top edge. After
// MaxOccluded of that, the detection is taken as it is.
func (t *Tracker) measure(s *strack, d obs) (z [4]float64, occluded bool) {
	z = xyah(d.Det)
	if !d.covered || s.fullH == 0 || z[3] >= 0.9*s.fullH {
		return z, false
	}
	if !s.occludedSince.IsZero() && t.now.Sub(s.occludedSince) > t.cfg.MaxOccluded {
		return z, false // covered for too long to be a passing occlusion: it's the real size
	}
	return [4]float64{z[0], float64(d.Y1) + s.fullH/2, s.fullA, s.fullH}, true
}

// refresh copies the Kalman state into the public fields, in camera coordinates.
func (t *Tracker) refresh(s *strack) {
	cx, cy, a, h := s.ks.mean[0], s.ks.mean[1], s.ks.mean[2], s.ks.mean[3]
	w := a * h
	asp := t.aspect()
	score := s.Box.Score
	s.Box = detect.Det{
		Class: s.Class, Label: s.Label, Score: score,
		X1: float32((cx - w/2) / asp), Y1: float32(cy - h/2), X2: float32((cx + w/2) / asp), Y2: float32(cy + h/2),
	}
	if fd := t.cfg.FrameDur.Seconds(); fd > 0 {
		s.VX = float32(s.ks.mean[4] / fd / asp)
		s.VY = float32(s.ks.mean[5] / fd)
	}
}

func (t *Tracker) aspect() float64 {
	if t.cfg.Aspect > 0 {
		return t.cfg.Aspect
	}
	return 1
}

// toInternal scales x by Aspect (see Config.Aspect).
func (t *Tracker) toInternal(d detect.Det) detect.Det {
	a := float32(t.aspect())
	d.X1 *= a
	d.X2 *= a
	return d
}

func (t *Tracker) dist(tracks []*strack, dets []obs, fuse bool) [][]float64 {
	c := make([][]float64, len(tracks))
	for i, s := range tracks {
		c[i] = make([]float64, len(dets))
		tb := kBox(s)
		for j, d := range dets {
			if t.cfg.SameClass && s.Class != d.Class {
				c[i][j] = 1
				continue
			}
			if t.cfg.Gate > 0 {
				if z, _ := t.measure(s, d); t.kf.poseGate(&s.ks, z, t.cfg.GateSlack[s.Class], t.cfg.GateFloor) > t.cfg.Gate {
					c[i][j] = 1
					continue
				}
			}
			iou := float64(detect.IoU(tb, d.Det))
			if fuse {
				iou *= float64(d.Score)
			}
			c[i][j] = 1 - iou
		}
	}
	return c
}

func (t *Tracker) dedup(tracked, lost []*strack) ([]*strack, []*strack) {
	dropT := map[*strack]bool{}
	dropL := map[*strack]bool{}
	for _, a := range tracked {
		if !a.confirmed {
			continue
		}
		for _, b := range lost {
			if t.cfg.SameClass && a.Class != b.Class {
				continue
			}
			if 1-float64(detect.IoU(kBox(a), kBox(b))) < t.cfg.Dup {
				if a.Last.Sub(a.First) >= b.Last.Sub(b.First) {
					dropL[b] = true
				} else {
					dropT[a] = true
				}
			}
		}
	}
	var nt, nl []*strack
	for _, s := range tracked {
		if !dropT[s] {
			nt = append(nt, s)
		}
	}
	for _, s := range lost {
		if !dropL[s] {
			nl = append(nl, s)
		}
	}
	return nt, nl
}

func kBox(s *strack) detect.Det {
	cx, cy, a, h := s.ks.mean[0], s.ks.mean[1], s.ks.mean[2], s.ks.mean[3]
	w := a * h
	return detect.Det{X1: float32(cx - w/2), Y1: float32(cy - h/2), X2: float32(cx + w/2), Y2: float32(cy + h/2)}
}

func xyah(d detect.Det) [4]float64 {
	w := float64(d.X2 - d.X1)
	h := float64(d.Y2 - d.Y1)
	if h < 1e-6 {
		h = 1e-6
	}
	return [4]float64{float64(d.X1) + w/2, float64(d.Y1) + h/2, w / h, h}
}
