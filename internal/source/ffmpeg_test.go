package source

import (
	"context"
	"fmt"
	"image"
	"image/png"
	"os"
	"path/filepath"
	"slices"
	"strings"
	"testing"
	"time"
)

func TestStreamRe(t *testing.T) {
	t.Parallel()
	tests := []struct {
		line string
		w, h int
	}{
		{"  Stream #0:0: Video: h264 (Main), yuvj420p(pc, bt709, progressive), 1280x720, 20 fps, 20 tbr, 90k tbn", 1280, 720},
		{"  Stream #0:0[0x100]: Video: hevc (Main), yuv420p(tv), 2560x1440 [SAR 1:1 DAR 16:9], 15 fps", 2560, 1440},
		{"  Stream #0:1: Video: h264 (High), yuv420p, 640x360, 10 fps", 640, 360},
		{"  Stream #0:1: Audio: aac (LC), 16000 Hz, mono, fltp", 0, 0},
		{"  Stream #0:0: Video: wrapped_avframe, rgb24(pc, gbr/unknown/unknown, progressive), 640x640, q=2-31", 640, 640},
	}
	for _, tt := range tests {
		m := streamRe.FindStringSubmatch(tt.line)
		var w, h int
		if m != nil {
			fmt.Sscan(m[1], &w)
			fmt.Sscan(m[2], &h)
		}
		if w != tt.w || h != tt.h {
			t.Errorf("%q: got %dx%d, want %dx%d", tt.line, w, h, tt.w, tt.h)
		}
	}
}

func TestArgs(t *testing.T) {
	t.Parallel()
	tests := []struct {
		name      string
		cfg       Config
		want, not []string
	}{
		{"rtsp", Config{URL: "rtsp://127.0.0.1:8554/a"}, []string{"-rtsp_transport", "-fflags"}, []string{"-re", "-skip_frame"}},
		{"file", Config{URL: "/tmp/clip.mkv"}, []string{"-re"}, []string{"-rtsp_transport"}},
		{"keyframes", Config{URL: "rtsp://x/a", Keyframes: true}, []string{"-skip_frame", "nokey"}, nil},
	}
	for _, tt := range tests {
		t.Run(tt.name, func(t *testing.T) {
			t.Parallel()
			a := New(tt.cfg).args()
			for _, w := range tt.want {
				if !slices.Contains(a, w) {
					t.Errorf("missing %s in %v", w, a)
				}
			}
			for _, n := range tt.not {
				if slices.Contains(a, n) {
					t.Errorf("unexpected %s in %v", n, a)
				}
			}
			if i := slices.Index(a, "-i"); i < 0 || a[i+1] != tt.cfg.URL {
				t.Errorf("-i not followed by the URL: %v", a)
			}
		})
	}
}

func TestRedact(t *testing.T) {
	t.Parallel()
	got := redact("[rtsp @ 0x5] method DESCRIBE failed: 401 rtsp://admin:s3cret@10.0.0.5:554/cam?x=1")
	if strings.Contains(got, "s3cret") || strings.Contains(got, "admin") || !strings.Contains(got, "10.0.0.5:554/cam") {
		t.Fatalf("got %q", got)
	}
	if plain := "rtsp://127.0.0.1:8554/doorbell"; redact(plain) != plain {
		t.Fatal("URL without credentials changed")
	}
}

// fakeFFmpeg writes a script that behaves like ffmpeg for runOnce: the stream line on
// stderr (well before the first frame, as ffmpeg does), frames on stdout, then an error
// line and exit 1.
func fakeFFmpeg(t *testing.T, size, frames int, streamLine string) string {
	t.Helper()
	p := filepath.Join(t.TempDir(), "ffmpeg")
	script := fmt.Sprintf(`#!/bin/sh
echo '%s' >&2
sleep 0.2
i=0
while [ $i -lt %d ]; do head -c %d /dev/zero; i=$((i+1)); done
echo 'Conversion failed! rtsp://u:pw@host/x' >&2
exit 1
`, streamLine, frames, size*size*3)
	if err := os.WriteFile(p, []byte(script), 0o700); err != nil {
		t.Fatal(err)
	}
	return p
}

func TestRunOnceReadsFramesAndReportsFFmpegError(t *testing.T) {
	// Not parallel: it writes an executable script, and a parallel test forking while it
	// is open for writing makes running it fail with "text file busy" (ETXTBSY).
	const size = 8
	bin := fakeFFmpeg(t, size, 3, "  Stream #0:0: Video: h264 (Main), yuv420p, 1280x720, 20 fps")
	s := New(Config{Name: "test", URL: "/dev/null", Size: size, FFmpeg: bin})
	err := s.runOnce(context.Background())
	f := s.Latest(0)
	if f == nil || f.Seq != 3 || f.W != 1280 || f.H != 720 || len(f.RGB) != size*size*3 {
		t.Fatalf("latest frame %+v", f)
	}
	if s.Latest(3) != nil {
		t.Fatal("Latest returned a frame that isn't newer")
	}
	// ffmpeg's last stderr line must be in the error (read before Wait), redacted.
	if err == nil || !strings.Contains(err.Error(), "Conversion failed") || strings.Contains(err.Error(), "pw@") {
		t.Fatalf("err = %v", err)
	}
	if s.PID() != 0 {
		t.Fatal("PID still set after exit")
	}
}

func TestRunOnceGivesUpWithoutSize(t *testing.T) {
	// Not parallel: it writes an executable script, and a parallel test forking while it
	// is open for writing makes running it fail with "text file busy" (ETXTBSY).
	const size = 8
	bin := fakeFFmpeg(t, size, 50, "no stream line here")
	s := New(Config{Name: "test", URL: "/dev/null", Size: size, FFmpeg: bin})
	err := s.runOnce(context.Background())
	if err == nil || !strings.Contains(err.Error(), "size") || s.Latest(0) != nil {
		t.Fatalf("err = %v, latest = %+v", err, s.Latest(0))
	}
}

func TestRunStopsWithContext(t *testing.T) {
	// Not parallel: it writes an executable script, and a parallel test forking while it
	// is open for writing makes running it fail with "text file busy" (ETXTBSY).
	bin := fakeFFmpeg(t, 8, 1, "x")
	s := New(Config{Name: "test", URL: "/dev/null", Size: 8, FFmpeg: bin})
	ctx, cancel := context.WithTimeout(context.Background(), 300*time.Millisecond)
	defer cancel()
	done := make(chan struct{})
	go func() {
		s.Run(ctx)
		close(done)
	}()
	select {
	case <-done:
	case <-time.After(5 * time.Second):
		t.Fatal("Run didn't return after the context ended")
	}
}

func TestSnapshot(t *testing.T) {
	// Not parallel: it writes an executable script, and a parallel test forking while it
	// is open for writing makes running it fail with "text file busy" (ETXTBSY).
	dir := t.TempDir()
	img := image.NewRGBA(image.Rect(0, 0, 32, 18))
	f, err := os.Create(filepath.Join(dir, "frame.png"))
	if err != nil {
		t.Fatal(err)
	}
	if err := png.Encode(f, img); err != nil {
		t.Fatal(err)
	}
	f.Close()
	bin := filepath.Join(dir, "ffmpeg")
	if err := os.WriteFile(bin, []byte("#!/bin/sh\ncat "+filepath.Join(dir, "frame.png")+"\n"), 0o700); err != nil {
		t.Fatal(err)
	}
	got, err := Snapshot(context.Background(), bin, "rtsp://u:pw@cam/x")
	if err != nil || got.Bounds().Dx() != 32 || got.Bounds().Dy() != 18 {
		t.Fatalf("snapshot %v, %v", got, err)
	}
	fail := filepath.Join(dir, "fail")
	os.WriteFile(fail, []byte("#!/bin/sh\necho 'connection refused rtsp://u:pw@cam/x' >&2\nexit 1\n"), 0o700)
	if _, err := Snapshot(context.Background(), fail, "rtsp://u:pw@cam/x"); err == nil || strings.Contains(err.Error(), "pw@") {
		t.Fatalf("failing ffmpeg: %v", err)
	}
}

// stallingFFmpeg writes a script that behaves like an ffmpeg stuck on a silent stream: the
// stream line (well before the first frame, as ffmpeg does: a frame read before the size
// is known is dropped), frames frames, then nothing, without exiting. Each start appends
// a line to the file starts. exec makes sleep ffmpeg's own process, so killing it closes
// the pipes (a child left holding stdout would keep runOnce waiting).
func stallingFFmpeg(t *testing.T, size, frames int, starts string) string {
	t.Helper()
	p := filepath.Join(t.TempDir(), "ffmpeg")
	script := fmt.Sprintf(`#!/bin/sh
echo start >> '%s'
echo '  Stream #0:0: Video: h264 (Main), yuv420p, 1280x720, 20 fps' >&2
sleep 0.2
i=0
while [ $i -lt %d ]; do head -c %d /dev/zero; i=$((i+1)); done
exec sleep 30
`, starts, frames, size*size*3)
	if err := os.WriteFile(p, []byte(script), 0o700); err != nil {
		t.Fatal(err)
	}
	return p
}

func TestRunOnceKillsStalledFFmpeg(t *testing.T) {
	// Not parallel: it writes an executable script, and a parallel test forking while it
	// is open for writing makes running it fail with "text file busy" (ETXTBSY).
	const size = 8
	tests := []struct {
		name   string
		frames int
		want   string
	}{
		{"after frames", 3, "no frame for 200ms"},
		{"before the first frame", 0, "no first frame 600ms after it started"},
	}
	for _, tt := range tests {
		t.Run(tt.name, func(t *testing.T) {
			bin := stallingFFmpeg(t, size, tt.frames, filepath.Join(t.TempDir(), "starts"))
			s := New(Config{Name: "test", URL: "/dev/null", Size: size, FFmpeg: bin,
				Stall: 200 * time.Millisecond, Start: 600 * time.Millisecond})
			t0 := time.Now()
			err := s.runOnce(context.Background())
			if took := time.Since(t0); took > 5*time.Second {
				t.Fatalf("runOnce took %s: the watchdog didn't kill ffmpeg", took)
			}
			if err == nil || !strings.Contains(err.Error(), tt.want) {
				t.Fatalf("err = %v, want %q", err, tt.want)
			}
			var seq uint64
			if f := s.Latest(0); f != nil {
				seq = f.Seq
			}
			if seq != uint64(tt.frames) {
				t.Fatalf("read %d frames, want %d", seq, tt.frames)
			}
		})
	}
}

func TestRunRestartsStalledFFmpegWithBackoff(t *testing.T) {
	// Not parallel: it writes an executable script, and a parallel test forking while it
	// is open for writing makes running it fail with "text file busy" (ETXTBSY).
	starts := filepath.Join(t.TempDir(), "starts")
	bin := stallingFFmpeg(t, 8, 2, starts)
	s := New(Config{Name: "test", URL: "/dev/null", Size: 8, FFmpeg: bin, Stall: 100 * time.Millisecond})
	// Start 1 at 0 s, killed at ~0.3 s; start 2 after the 1 s backoff, killed at ~1.6 s;
	// start 3 only after 2 s more. Without the watchdog there is one start; without
	// backoff, dozens.
	ctx, cancel := context.WithTimeout(context.Background(), 2500*time.Millisecond)
	defer cancel()
	s.Run(ctx)
	b, _ := os.ReadFile(starts)
	if n := strings.Count(string(b), "start"); n != 2 {
		t.Fatalf("ffmpeg started %d times, want 2", n)
	}
	if f := s.Latest(0); f == nil || f.Seq != 4 {
		t.Fatalf("latest %+v, want frame 4 (2 per run)", f)
	}
}

func TestStallDefaults(t *testing.T) {
	t.Parallel()
	tests := []struct {
		cfg          Config
		stall, start time.Duration
	}{
		{Config{}, 20 * time.Second, 40 * time.Second},
		{Config{Keyframes: true}, 20 * time.Second, 40 * time.Second},
		{Config{FPS: 0.1}, 50 * time.Second, 70 * time.Second}, // 5 frame intervals
		{Config{Stall: time.Minute}, time.Minute, 80 * time.Second},
		{Config{Stall: 5 * time.Second, Start: 9 * time.Second}, 5 * time.Second, 9 * time.Second},
	}
	for _, tt := range tests {
		s := New(tt.cfg)
		if s.cfg.Stall != tt.stall || s.cfg.Start != tt.start {
			t.Errorf("%+v: stall %s start %s, want %s %s", tt.cfg, s.cfg.Stall, s.cfg.Start, tt.stall, tt.start)
		}
	}
}
