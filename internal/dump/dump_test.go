package dump

import (
	"bytes"
	"errors"
	"reflect"
	"strings"
	"sync"
	"testing"

	"github.com/eduardpaul/goculus/internal/detect"
)

func TestRoundTrip(t *testing.T) {
	t.Parallel()
	in := []Frame{
		{Cam: "door", T: 1, W: 1280, H: 720, Dets: []detect.Det{{Class: 0, Label: "person", Score: 0.9, X1: 0.1, Y1: 0.2, X2: 0.3, Y2: 0.9}}},
		{Cam: "yard", T: 2, W: 640, H: 480},
	}
	var buf bytes.Buffer
	enc := NewEncoder(&buf)
	for _, f := range in {
		if err := enc.Encode(f); err != nil {
			t.Fatal(err)
		}
	}
	var out []Frame
	if err := Read(&buf, func(f Frame) error { out = append(out, f); return nil }); err != nil {
		t.Fatal(err)
	}
	if len(out) != 2 || out[0].Cam != "door" || len(out[0].Dets) != 1 || !reflect.DeepEqual(out[0].Dets[0], in[0].Dets[0]) || out[1].H != 480 {
		t.Fatalf("got %+v", out)
	}
}

func TestReadErrors(t *testing.T) {
	t.Parallel()
	err := Read(strings.NewReader(`{"cam":"a"}`+"\nnot json\n"), func(Frame) error { return nil })
	if err == nil || !strings.Contains(err.Error(), "line 2") {
		t.Fatalf("malformed line: %v", err)
	}
	stop := errors.New("stop")
	n := 0
	err = Read(strings.NewReader("{}\n{}\n{}\n"), func(Frame) error { n++; return stop })
	if !errors.Is(err, stop) || n != 1 {
		t.Fatalf("fn error: %v after %d frames", err, n)
	}
}

func TestEncoderConcurrent(t *testing.T) {
	t.Parallel()
	var buf bytes.Buffer
	enc := NewEncoder(&buf)
	var wg sync.WaitGroup
	for i := range 8 {
		wg.Go(func() {
			for range 50 {
				if err := enc.Encode(Frame{Cam: string(rune('a' + i)), T: 1}); err != nil {
					t.Error(err)
				}
			}
		})
	}
	wg.Wait()
	n := 0
	if err := Read(&buf, func(Frame) error { n++; return nil }); err != nil || n != 400 {
		t.Fatalf("read %d frames, err %v; lines interleaved?", n, err)
	}
}
