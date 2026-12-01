// Package dump records every frame's detections as JSON lines, and reads them back.
// Recorded real sequences let the tracker (and zones) be tested and tuned without the
// cameras or the detector: tools/trackreplay runs them.
package dump

import (
	"bufio"
	"encoding/json"
	"fmt"
	"io"
	"sync"

	"github.com/eduardpaul/goculus/internal/detect"
)

// Frame is one line: a camera frame's time, the camera image size, and its detections
// in camera coordinates.
type Frame struct {
	Cam  string       `json:"cam"`
	T    int64        `json:"t"` // unix ns
	W    int          `json:"w"`
	H    int          `json:"h"`
	Dets []detect.Det `json:"dets"`
}

// Encoder writes frames as JSON lines. It is safe for concurrent use.
type Encoder struct {
	mu  sync.Mutex
	enc *json.Encoder
}

// NewEncoder writes to w.
func NewEncoder(w io.Writer) *Encoder { return &Encoder{enc: json.NewEncoder(w)} }

// Encode writes one frame as one line.
func (e *Encoder) Encode(f Frame) error {
	e.mu.Lock()
	defer e.mu.Unlock()
	return e.enc.Encode(f)
}

// maxLine is the longest line Read accepts (a frame with thousands of detections).
const maxLine = 16 << 20

// Read calls fn for every frame in r, in order, and stops at the first error (fn's
// errors are returned unchanged).
func Read(r io.Reader, fn func(Frame) error) error {
	sc := bufio.NewScanner(r)
	sc.Buffer(make([]byte, 64<<10), maxLine)
	line := 0
	for sc.Scan() {
		line++
		var f Frame
		if err := json.Unmarshal(sc.Bytes(), &f); err != nil {
			return fmt.Errorf("dump: line %d: %w", line, err)
		}
		if err := fn(f); err != nil {
			return err
		}
	}
	if err := sc.Err(); err != nil {
		return fmt.Errorf("dump: after line %d: %w", line, err)
	}
	return nil
}
