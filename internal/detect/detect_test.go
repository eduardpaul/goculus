package detect

import (
	"context"
	"math"
	"slices"
	"strings"
	"testing"
)

func near(a, b float32) bool { return math.Abs(float64(a-b)) < 1e-4 }

func TestNewLetterbox(t *testing.T) {
	t.Parallel()
	// Scaled sizes as ffmpeg 8 reports them (showinfo) for
	// scale=640:640:force_original_aspect_ratio=decrease:force_divisible_by=2.
	tests := []struct {
		w, h       int
		padX, padY int
	}{
		{1280, 720, 0, 140}, // → 640×360
		{2560, 1440, 0, 140},
		{640, 480, 0, 80},   // → 640×480
		{704, 576, 0, 58},   // D1 PAL → 640×524 (523.6 rounds up)
		{720, 1280, 140, 0}, // portrait → 360×640
		{640, 640, 0, 0},
	}
	for _, tt := range tests {
		lb := NewLetterbox(640, tt.w, tt.h)
		if lb.PadX != tt.padX || lb.PadY != tt.padY {
			t.Errorf("%dx%d: pads %d,%d, want %d,%d", tt.w, tt.h, lb.PadX, lb.PadY, tt.padX, tt.padY)
		}
	}
}

func TestUnbox(t *testing.T) {
	t.Parallel()
	lb := NewLetterbox(640, 1280, 720)
	// The content's top edge (y=140 of 640) maps to 0, its bottom edge (500) to 1.
	d, ok := lb.Unbox(Det{X1: 0.25, Y1: 140.0 / 640, X2: 0.75, Y2: 500.0 / 640})
	if !ok || !near(d.X1, 0.25) || !near(d.Y1, 0) || !near(d.X2, 0.75) || !near(d.Y2, 1) {
		t.Fatalf("got %+v ok=%v", d, ok)
	}
	// Partly in the padding: clamped.
	d, ok = lb.Unbox(Det{X1: 0.1, Y1: 0.1, X2: 0.2, Y2: 0.3})
	if !ok || d.Y1 != 0 {
		t.Fatalf("clamp: %+v ok=%v", d, ok)
	}
	// Entirely in the top padding: dropped.
	if _, ok := lb.Unbox(Det{X1: 0.2, Y1: 0.05, X2: 0.4, Y2: 0.15}); ok {
		t.Fatal("box in the padding kept")
	}
	// Portrait: padding on the sides.
	d, ok = NewLetterbox(640, 720, 1280).Unbox(Det{X1: 140.0 / 640, Y1: 0, X2: 500.0 / 640, Y2: 1})
	if !ok || !near(d.X1, 0) || !near(d.X2, 1) {
		t.Fatalf("portrait: %+v", d)
	}
}

func TestIoUAndFoot(t *testing.T) {
	t.Parallel()
	a := Det{X1: 0, Y1: 0, X2: 0.5, Y2: 0.5}
	if !near(IoU(a, a), 1) || !near(IoU(a, Det{X1: 0.25, X2: 0.75, Y2: 0.5}), 1.0/3) || IoU(a, Det{X1: 0.6, X2: 1, Y1: 0.6, Y2: 1}) != 0 {
		t.Fatal("IoU")
	}
	if x, y := (Det{X1: 0.2, Y1: 0.1, X2: 0.4, Y2: 0.9}).Foot(); !near(x, 0.3) || !near(y, 0.9) {
		t.Fatalf("Foot = %v,%v", x, y)
	}
}

type fakeDetector struct{}

func (fakeDetector) Input() InputSpec { return InputSpec{Size: 32, Batch: 1} }
func (fakeDetector) Detect(context.Context, [][]byte, float32, map[int]bool) ([][]Det, error) {
	return nil, nil
}
func (fakeDetector) String() string { return "fake" }
func (fakeDetector) Close() error   { return nil }

func TestRegistry(t *testing.T) {
	t.Parallel()
	// The registry is global: use names no other test uses.
	Register("test-fake", func(Config) (Detector, error) { return fakeDetector{}, nil })
	if !slices.Contains(Types(), "test-fake") {
		t.Fatalf("Types() = %v", Types())
	}
	d, err := New(Config{Type: "test-fake"})
	if err != nil || d.String() != "fake" {
		t.Fatalf("New = %v, %v", d, err)
	}
	if _, err := New(Config{Type: "test-missing"}); err == nil || !strings.Contains(err.Error(), "test-missing") {
		t.Fatalf("unknown type: %v", err)
	}
	defer func() {
		if recover() == nil {
			t.Fatal("registering twice didn't panic")
		}
	}()
	Register("test-fake", func(Config) (Detector, error) { return fakeDetector{}, nil })
}

func TestLabels(t *testing.T) {
	t.Parallel()
	if Label(0) != "person" || Label(15) != "cat" || Label(16) != "dog" || Label(99) != "?" {
		t.Fatal("Label")
	}
	if ClassID("dog") != 16 || ClassID("nope") != -1 {
		t.Fatal("ClassID")
	}
}
