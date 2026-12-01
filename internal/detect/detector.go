package detect

import (
	"context"
	"fmt"
	"io"
	"maps"
	"slices"
	"sync"
)

// InputSpec is the frame a Detector takes: Size×Size RGB24 (letterboxed), up to Batch
// frames per Detect call.
type InputSpec struct {
	Size  int
	Batch int
}

// Detector finds objects in frames. Plugins implement it (plugins/hailo).
//
// The interface is narrow on purpose (frames in, boxes out) so a detector could also run
// out of process later without the rest of goculus changing. Implementations must be safe
// for concurrent use. String says in one line what is loaded (model, decoder, batch).
type Detector interface {
	// Input is the frame the detector takes.
	Input() InputSpec
	// Detect runs up to Input().Batch frames (each Size×Size×3 bytes) and returns, per
	// frame, the detections with score ≥ minScore, in model-input coordinates, with Label
	// set. Only classes with keep[c] true are returned (nil keeps all). ctx is checked
	// before the frames go to the device; a call already running isn't interrupted.
	Detect(ctx context.Context, frames [][]byte, minScore float32, keep map[int]bool) ([][]Det, error)
	fmt.Stringer
	io.Closer
}

// Config selects and sets up a detector.
type Config struct {
	Type  string // registered type, e.g. "hailo"
	Model string // model file
	Pose  string // pose model file (optional): keypoints for people, see Det.Keypoints
	Batch int    // frames per call; 0 lets the detector choose
}

// Factory builds a detector of one type.
type Factory func(cfg Config) (Detector, error)

var (
	mu      sync.RWMutex
	factory = map[string]Factory{}
)

// Register makes a detector type available. Plugins call it from init; they are linked
// in by a blank import in cmd/goculus (behind a build tag when they need native code).
func Register(typ string, f Factory) {
	mu.Lock()
	defer mu.Unlock()
	if _, dup := factory[typ]; dup {
		panic("detect: type registered twice: " + typ)
	}
	factory[typ] = f
}

// Types lists the registered detector types, sorted (empty, not nil, when none).
func Types() []string {
	mu.RLock()
	defer mu.RUnlock()
	return append([]string{}, slices.Sorted(maps.Keys(factory))...)
}

// New builds the detector cfg selects.
func New(cfg Config) (Detector, error) {
	mu.RLock()
	f := factory[cfg.Type]
	mu.RUnlock()
	if f == nil {
		return nil, fmt.Errorf("detect: unknown detector type %q (this build has: %v; hailo needs -tags hailo)",
			cfg.Type, Types())
	}
	return f(cfg)
}
