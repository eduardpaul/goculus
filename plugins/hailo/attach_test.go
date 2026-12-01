//go:build hailo

package hailo

import (
	"testing"

	"github.com/eduardpaul/go-hailort/postprocess"

	"github.com/eduardpaul/goculus/internal/detect"
)

func pose(x1, y1, x2, y2, nose float32) postprocess.Pose {
	kps := make([]postprocess.Keypoint, 17)
	kps[postprocess.KpNose] = postprocess.Keypoint{X: nose, Y: y1, Score: 0.9}
	return postprocess.Pose{Box: postprocess.Box{Score: 0.8, X1: x1, Y1: y1, X2: x2, Y2: y2}, Keypoints: kps}
}

// Each person takes the pose that overlaps it most, each pose goes to one person (the
// surest first), and other labels and far poses get nothing.
func TestAttach(t *testing.T) {
	t.Parallel()
	dets := []detect.Det{
		{Label: "person", Score: 0.9, X1: 0.10, Y1: 0.1, X2: 0.20, Y2: 0.5},
		{Label: "person", Score: 0.8, X1: 0.11, Y1: 0.1, X2: 0.21, Y2: 0.5}, // a duplicate of the first
		{Label: "car", Score: 0.9, X1: 0.50, Y1: 0.5, X2: 0.70, Y2: 0.7},
		{Label: "person", Score: 0.7, X1: 0.80, Y1: 0.1, X2: 0.90, Y2: 0.5},
	}
	poses := []postprocess.Pose{
		pose(0.80, 0.1, 0.90, 0.5, 0.85),
		pose(0.10, 0.1, 0.20, 0.5, 0.15),
		pose(0.50, 0.5, 0.70, 0.7, 0.60), // on the car: no person there
	}
	attach(dets, poses)
	if k := dets[0].Keypoints; len(k) != 17 || k[detect.KpNose].X != 0.15 {
		t.Fatalf("person 0 keypoints %v", k)
	}
	if dets[1].Keypoints != nil {
		t.Fatalf("the duplicate took a pose already taken: %v", dets[1].Keypoints)
	}
	if dets[2].Keypoints != nil {
		t.Fatal("a car got keypoints")
	}
	if k := dets[3].Keypoints; len(k) != 17 || k[detect.KpNose].X != 0.85 {
		t.Fatalf("person 3 keypoints %v", k)
	}
}
