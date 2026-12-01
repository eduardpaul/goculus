//go:build hailo

// Package hailo is the detector plugin for Hailo accelerators (Hailo‑8, Hailo‑8L), on
// go-hailort. It registers the detector type "hailo".
//
// It opens the HEF, then picks the decoder from the model's outputs:
//   - one NMS-by-class output (YOLOv5/v8/11 HEFs with the post-process op): libhailort
//     returns boxes; the NMS score threshold follows minScore;
//   - box and class tensor pairs (YOLO26 HEFs): decoded in Go (postprocess.YOLO26).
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
	"sync"

	hailort "github.com/eduardpaul/go-hailort"
	"github.com/eduardpaul/go-hailort/postprocess"

	"github.com/eduardpaul/goculus/internal/detect"
)

func init() { detect.Register("hailo", newDetector) }

type detector struct {
	md   *hailort.Model
	y26  *postprocess.YOLO26
	nms  *hailort.StreamInfo // the NMS output, for NMS models
	desc string

	mu     sync.Mutex // makes "set the NMS threshold, then infer" one step
	lastTh float32
}

func newDetector(cfg detect.Config) (detect.Detector, error) {
	if cfg.Model == "" {
		return nil, errors.New("hailo: no model")
	}
	batch := max(cfg.Batch, 1)
	md, err := hailort.Open(cfg.Model, hailort.Options{Batch: batch})
	if err != nil {
		return nil, err
	}
	d, err := withDecoder(md, cfg.Model)
	if err != nil {
		return nil, errors.Join(err, md.Close())
	}
	return d, nil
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
	return out, errors.Join(err, decodeErr)
}

func (d *detector) Close() error { return d.md.Close() }
