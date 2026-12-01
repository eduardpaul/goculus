// Package detect holds what detection means in goculus: the Det type, the Detector
// interface that plugins implement, their registry, and the letterbox geometry that maps
// model-input boxes back to the camera image.
package detect

// Det is one detection. Box coordinates are normalized (0–1, origin top-left): to the
// model input when a Detector returns them, to the camera image after Letterbox.Unbox.
type Det struct {
	Class int     `json:"class"`
	Label string  `json:"label"`
	Score float32 `json:"score"`
	X1    float32 `json:"x1"`
	Y1    float32 `json:"y1"`
	X2    float32 `json:"x2"`
	Y2    float32 `json:"y2"`
	// Keypoints of a person (pose models): the 17 COCO keypoints, in the same coordinates
	// as the box; nil when the detector gives none.
	Keypoints []Keypoint `json:"kp,omitempty"`
}

// Keypoint is a body point and how sure the model is of it (0–1; low when hidden).
type Keypoint struct {
	X     float32 `json:"x"`
	Y     float32 `json:"y"`
	Score float32 `json:"s"`
}

// The 17 COCO keypoints, in order.
const (
	KpNose = iota
	KpLeftEye
	KpRightEye
	KpLeftEar
	KpRightEar
	KpLeftShoulder
	KpRightShoulder
	KpLeftElbow
	KpRightElbow
	KpLeftWrist
	KpRightWrist
	KpLeftHip
	KpRightHip
	KpLeftKnee
	KpRightKnee
	KpLeftAnkle
	KpRightAnkle
	NumKeypoints
)

// Foot is the bottom centre of the box: where a person or a pet stands.
func (d Det) Foot() (x, y float32) { return (d.X1 + d.X2) / 2, d.Y2 }

// Letterbox describes how a W×H camera frame was fitted into a Size×Size model input:
// scaled by Scale and centred with PadX/PadY pixels on each side (as ffmpeg's
// scale=…:force_original_aspect_ratio=decrease:force_divisible_by=2,pad=…:(ow-iw)/2:(oh-ih)/2
// does).
type Letterbox struct {
	Size       int
	W, H       int
	Scale      float32
	PadX, PadY int
}

// NewLetterbox is the letterbox ffmpeg makes to fit a w×h frame into size×size, with the
// same integer arithmetic as its scale filter (force_original_aspect_ratio=decrease,
// force_divisible_by=2): each side is rescaled rounding to nearest (av_rescale), capped
// at size, then rounded down to an even number. A 704×576 frame becomes 640×524.
func NewLetterbox(size, w, h int) Letterbox {
	sw := min(rescale(size, w, h), size) &^ 1
	sh := min(rescale(size, h, w), size) &^ 1
	s := min(float32(size)/float32(w), float32(size)/float32(h))
	return Letterbox{Size: size, W: w, H: h, Scale: s, PadX: (size - sw) / 2, PadY: (size - sh) / 2}
}

// rescale is a·b/c rounded to nearest, halves away from zero (ffmpeg's av_rescale).
func rescale(a, b, c int) int { return (a*b + c/2) / c }

// Unbox maps a detection from model-input coordinates to camera coordinates, clamped to
// the image. ok is false when nothing of the box is inside the image (it lies in the
// padding).
func (lb Letterbox) Unbox(d Det) (Det, bool) {
	sz := float32(lb.Size)
	cw := sz - 2*float32(lb.PadX)
	ch := sz - 2*float32(lb.PadY)
	fx := func(v float32) float32 { return clamp((v*sz - float32(lb.PadX)) / cw) }
	fy := func(v float32) float32 { return clamp((v*sz - float32(lb.PadY)) / ch) }
	d.X1, d.Y1, d.X2, d.Y2 = fx(d.X1), fy(d.Y1), fx(d.X2), fy(d.Y2)
	if d.Keypoints != nil {
		kps := make([]Keypoint, len(d.Keypoints))
		for i, k := range d.Keypoints {
			kps[i] = Keypoint{X: fx(k.X), Y: fy(k.Y), Score: k.Score}
		}
		d.Keypoints = kps
	}
	return d, d.X2 > d.X1 && d.Y2 > d.Y1
}

func clamp(v float32) float32 { return min(max(v, 0), 1) }

// IoU of two boxes in the same coordinate space.
func IoU(a, b Det) float32 {
	ix := min(a.X2, b.X2) - max(a.X1, b.X1)
	iy := min(a.Y2, b.Y2) - max(a.Y1, b.Y1)
	if ix <= 0 || iy <= 0 {
		return 0
	}
	inter := ix * iy
	union := (a.X2-a.X1)*(a.Y2-a.Y1) + (b.X2-b.X1)*(b.Y2-b.Y1) - inter
	if union <= 0 {
		return 0
	}
	return inter / union
}
