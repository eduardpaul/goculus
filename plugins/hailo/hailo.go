//go:build hailo

// Package hailo is the detector plugin for Hailo accelerators (Hailo‑8, Hailo‑8L), on
// go-hailort. It registers the detector type "hailo".
//
// It opens the HEF, then picks the decoder from the model's outputs:
//   - one NMS-by-class output (YOLOv5/v8/11 HEFs with the post-process op): libhailort
//     returns boxes; the NMS score threshold follows minScore;
//   - box and class tensor pairs (YOLO26 HEFs): decoded in Go (postprocess.YOLO26).
//
// With a pose model (a YOLOv8 pose HEF, detect.Config.Pose) both run on one shared virtual
// device (a process can have only one): frames where the detector found people go through
// the pose model too, and each person box takes the keypoints of the pose that overlaps it
// most. The pose model must take the same input size as the detector.
//
// Batch: single-context models gain nothing from it; multi-context ones (most Model Zoo
// models on a Hailo‑8) need one frame per camera per batch to keep up. goculus sets it to
// the number of cameras when the config doesn't.
package hailo

import (
	"context"
	"errors"
	"fmt"
	"path/filepath"
	"slices"
	"sync"

	hailort "github.com/eduardpaul/go-hailort"
	"github.com/eduardpaul/go-hailort/postprocess"

	"github.com/eduardpaul/goculus/internal/detect"
)

func init() { detect.Register("hailo", newDetector) }

type detector struct {
	dev  *hailort.Device
	md   *hailort.Model
	y26  *postprocess.YOLO26
	nms  *hailort.StreamInfo // the NMS output, for NMS models
	pose *poser              // nil without a pose model
	desc string

	mu     sync.Mutex // makes "set the NMS threshold, then infer" one step
	lastTh float32
}

func newDetector(cfg detect.Config) (detect.Detector, error) {
	if cfg.Model == "" {
		return nil, errors.New("hailo: no model")
	}
	batch := max(cfg.Batch, 1)
	dev, err := hailort.OpenDevice(false)
	if err != nil {
		return nil, err
	}
	md, err := dev.Open(cfg.Model, hailort.Options{Batch: batch})
	if err != nil {
		return nil, errors.Join(err, dev.Close())
	}
	d, err := withDecoder(md, cfg.Model)
	if err != nil {
		return nil, errors.Join(err, md.Close(), dev.Close())
	}
	d.dev = dev
	if cfg.Pose != "" {
		pm, err := dev.Open(cfg.Pose, hailort.Options{Batch: batch})
		if err != nil {
			return nil, errors.Join(err, d.Close())
		}
		if d.pose, err = newPoser(pm, cfg.Pose, md.Input()); err != nil {
			return nil, errors.Join(err, pm.Close(), d.Close())
		}
		d.desc += "; pose " + filepath.Base(cfg.Pose) + ": " + d.pose.dec.String()
	}
	return d, nil
}

// poser is the pose model.
type poser struct {
	md  *hailort.Model
	dec *postprocess.YOLOv8Pose
}

// Pose boxes below poseMinScore aren't considered, and a person box takes a pose only
// when they overlap by poseMinIoU.
const (
	poseMinScore = 0.25
	poseMinIoU   = 0.5
)

func newPoser(md *hailort.Model, path string, detIn hailort.StreamInfo) (*poser, error) {
	in := md.Input()
	if in.Width != detIn.Width || in.Height != detIn.Height || in.Features != detIn.Features {
		return nil, fmt.Errorf("hailo: pose model %s: input %dx%dx%d, the detector's is %dx%dx%d",
			path, in.Width, in.Height, in.Features, detIn.Width, detIn.Height, detIn.Features)
	}
	var shapes []postprocess.Tensor
	logits := false
	for _, o := range md.Outputs() {
		if o.NMS || o.Order != hailort.OrderNHWC || o.FrameSize != o.Height*o.Width*o.Features*4 {
			return nil, fmt.Errorf("hailo: pose model %s: output %s (%s) isn't a float32 nhwc tensor", path, o.Name, o.Order)
		}
		shapes = append(shapes, postprocess.Tensor{Name: o.Name, H: o.Height, W: o.Width, C: o.Features})
		if o.Features == 1 && (0-o.QuantZero)*o.QuantScale < 0 { // a score that can go negative: logits
			logits = true
		}
	}
	dec, err := postprocess.NewYOLOv8Pose(in.Width, shapes)
	if err != nil {
		return nil, fmt.Errorf("hailo: pose model %s: %w", path, err)
	}
	if dec.Keypoints() != detect.NumKeypoints {
		return nil, fmt.Errorf("hailo: pose model %s: %d keypoints, want %d (COCO)", path, dec.Keypoints(), detect.NumKeypoints)
	}
	dec.ScoreLogits = logits
	return &poser{md: md, dec: dec}, nil
}

// attach gives each person box (best score first) the keypoints of the free pose that
// overlaps it most.
func attach(dets []detect.Det, poses []postprocess.Pose) {
	used := make([]bool, len(poses))
	for i := range dets {
		d := &dets[i]
		if d.Label != "person" {
			continue
		}
		box := postprocess.Box{X1: d.X1, Y1: d.Y1, X2: d.X2, Y2: d.Y2}
		best, bi := float32(poseMinIoU), -1
		for j, p := range poses {
			if iou := postprocess.IoU(box, p.Box); !used[j] && iou >= best {
				best, bi = iou, j
			}
		}
		if bi < 0 {
			continue
		}
		used[bi] = true
		d.Keypoints = make([]detect.Keypoint, len(poses[bi].Keypoints))
		for k, kp := range poses[bi].Keypoints {
			d.Keypoints[k] = detect.Keypoint{X: kp.X, Y: kp.Y, Score: kp.Score}
		}
	}
}

// withDecoder checks the model's input and picks the decoder its outputs call for.
func withDecoder(md *hailort.Model, model string) (*detector, error) {
	in := md.Input()
	if in.Width != in.Height || in.Features != 3 {
		return nil, fmt.Errorf("hailo: %s: input %dx%dx%d, want a square rgb input",
			model, in.Width, in.Height, in.Features)
	}
	d := &detector{md: md, lastTh: -1}
	outs := md.Outputs()
	var kind string
	if len(outs) == 1 && outs[0].NMS {
		d.nms = &outs[0]
		kind = "nms by class (libhailort)"
	} else {
		var shapes []postprocess.Tensor
		for _, o := range outs {
			plain := !o.NMS && o.Order == hailort.OrderNHWC && o.FrameSize == o.Height*o.Width*o.Features*4
			if !plain {
				return nil, fmt.Errorf("hailo: %s: output %s (%s) is neither nms by class nor a float32 nhwc tensor",
					model, o.Name, o.Order)
			}
			shapes = append(shapes, postprocess.Tensor{Name: o.Name, H: o.Height, W: o.Width, C: o.Features})
		}
		y26, err := postprocess.NewYOLO26(in.Width, shapes)
		if err != nil {
			return nil, fmt.Errorf("hailo: %s: no decoder for these outputs: %w", model, err)
		}
		d.y26 = y26
		kind = y26.String()
	}
	d.desc = fmt.Sprintf("hailo %s, %dx%d, batch %d, %s", filepath.Base(model), in.Width, in.Height, md.Batch(), kind)
	return d, nil
}

func (d *detector) Input() detect.InputSpec {
	return detect.InputSpec{Size: d.md.Input().Width, Batch: d.md.Batch()}
}

func (d *detector) String() string { return d.desc }

func (d *detector) Detect(ctx context.Context, frames [][]byte, minScore float32, keep map[int]bool) ([][]detect.Det, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.nms != nil && minScore != d.lastTh {
		if err := d.md.SetNMSScoreThreshold(0, minScore); err != nil {
			return nil, err
		}
		d.lastTh = minScore
	}
	out := make([][]detect.Det, len(frames))
	var decodeErr error
	err := d.md.Infer(frames, func(i int, outs [][]float32) {
		var boxes []postprocess.Box
		if d.y26 != nil {
			var err error
			if boxes, err = d.y26.Decode(outs, minScore, keep); err != nil {
				decodeErr = errors.Join(decodeErr, err)
				return
			}
		} else {
			boxes = postprocess.NMSByClass(outs[0], d.nms.NMSClasses, d.nms.NMSMaxPerClass, minScore, keep)
		}
		dets := make([]detect.Det, len(boxes))
		for j, b := range boxes {
			dets[j] = detect.Det{Class: b.Class, Label: detect.Label(b.Class), Score: b.Score,
				X1: b.X1, Y1: b.Y1, X2: b.X2, Y2: b.Y2}
		}
		out[i] = dets
	})
	if err != nil || decodeErr != nil || d.pose == nil {
		return out, errors.Join(err, decodeErr)
	}
	return out, d.poses(frames, out)
}

// poses runs the pose model on the frames with people and attaches the keypoints. Dets
// are sorted by score (decoders return them so), so the surest boxes choose first.
func (d *detector) poses(frames [][]byte, out [][]detect.Det) error {
	var idx []int
	for i, dets := range out {
		if slices.ContainsFunc(dets, func(x detect.Det) bool { return x.Label == "person" }) {
			idx = append(idx, i)
		}
	}
	if len(idx) == 0 {
		return nil
	}
	batch := make([][]byte, len(idx))
	for j, i := range idx {
		batch[j] = frames[i]
	}
	var decodeErr error
	err := d.pose.md.Infer(batch, func(j int, outs [][]float32) {
		poses, err := d.pose.dec.Decode(outs, poseMinScore)
		if err != nil {
			decodeErr = errors.Join(decodeErr, err)
			return
		}
		attach(out[idx[j]], poses)
	})
	return errors.Join(err, decodeErr)
}

// Close releases the models, then the device.
func (d *detector) Close() error {
	var errs []error
	if d.pose != nil {
		errs = append(errs, d.pose.md.Close())
	}
	errs = append(errs, d.md.Close())
	if d.dev != nil {
		errs = append(errs, d.dev.Close())
	}
	return errors.Join(errs...)
}
