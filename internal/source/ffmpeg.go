// Package source reads decoded frames of a camera from ffmpeg.
//
// ffmpeg pulls the camera from go2rtc, decodes it, keeps FPS frames per second, letterboxes
// them into a Size×Size RGB image and writes them raw to a pipe. Go never decodes or
// scales: it only reads fixed-size frames. The latest frame wins; older unread ones are
// dropped, so a slow consumer never builds up latency.
//
// ffmpeg is restarted when it exits, and killed (then restarted) when it stops sending
// frames without exiting: see Config.Stall.
package source

import (
	"bufio"
	"cmp"
	"context"
	"errors"
	"fmt"
	"io"
	"log/slog"
	"net/url"
	"os/exec"
	"regexp"
	"strconv"
	"strings"
	"sync"
	"time"
)

// Config describes one camera's frame source.
type Config struct {
	Name      string
	URL       string  // rtsp://127.0.0.1:8554/<stream>, or a video file (played at its own speed)
	FPS       float64 // frames per second kept (default 5)
	Size      int     // model input side in pixels (default 640)
	Keyframes bool    // decode only I-frames (-skip_frame nokey)
	FFmpeg    string  // ffmpeg binary (default "ffmpeg")
	Logger    *slog.Logger

	// Stall: ffmpeg is killed and restarted when it sends no frame for this long
	// (default 20 s, or 5 frame intervals at a very low FPS). ffmpeg can stay connected
	// and wait forever: when a camera behind go2rtc restarted, go2rtc had it back within
	// a minute, but the ffmpeg reading go2rtc's restream got no frame for 16 minutes and
	// its -timeout never fired (the session presumably wasn't idle). Keyframe-only
	// decoding sends a frame per I-frame (every 0.5–2 s, rarely more), so 20 s is well
	// clear of a slow stream and still short next to a camera left blind.
	Stall time.Duration
	// Start: how long ffmpeg may take to its first frame: connect (its own -timeout is
	// 10 s), probe the stream and wait for an I-frame (default Stall + 20 s).
	Start time.Duration
}

// defaultStall and startGrace give Config.Stall and Config.Start their defaults.
const (
	defaultStall = 20 * time.Second
	startGrace   = 20 * time.Second
)

// Frame is one decoded, letterboxed frame. Frames are shared between goroutines and must
// not be modified: copy RGB before changing it.
type Frame struct {
	Cam  string
	Seq  uint64
	Time time.Time // when the frame arrived from ffmpeg
	W, H int       // camera frame size (before the letterbox)
	RGB  []byte    // Size×Size×3
}

// Source runs ffmpeg for one camera and keeps its latest frame. Create it with New and
// start it with Run; Latest and PID are safe to call from other goroutines.
type Source struct {
	cfg Config
	log *slog.Logger

	mu     sync.Mutex
	latest *Frame
	seq    uint64
	pid    int
}

// New prepares a source; nothing runs until Run.
func New(cfg Config) *Source {
	cfg.FFmpeg = cmp.Or(cfg.FFmpeg, "ffmpeg")
	cfg.Size = cmp.Or(cfg.Size, 640)
	cfg.FPS = cmp.Or(cfg.FPS, 5)
	cfg.Stall = cmp.Or(cfg.Stall, max(defaultStall, time.Duration(5*float64(time.Second)/cfg.FPS)))
	cfg.Start = cmp.Or(cfg.Start, cfg.Stall+startGrace)
	lg := cmp.Or(cfg.Logger, slog.Default())
	return &Source{cfg: cfg, log: lg.With("cam", cfg.Name)}
}

// Name is the camera's name.
func (s *Source) Name() string { return s.cfg.Name }

// Latest returns the newest frame if it is newer than seq, or nil.
func (s *Source) Latest(seq uint64) *Frame {
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.latest == nil || s.latest.Seq <= seq {
		return nil
	}
	return s.latest
}

// PID of the running ffmpeg (0 when not running), for CPU accounting.
func (s *Source) PID() int {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.pid
}

// Run keeps ffmpeg running until ctx ends, restarting it with backoff (1 s doubling to
// 30 s, back to 1 s after a run of a minute or more) when it exits or stalls. A stalled
// run lasts at least Stall, so a source that keeps stalling restarts at that pace at
// most, and backs off like any other failure.
func (s *Source) Run(ctx context.Context) {
	backoff := time.Second
	for ctx.Err() == nil {
		start := time.Now()
		err := s.runOnce(ctx)
		if ctx.Err() != nil {
			return
		}
		if time.Since(start) > time.Minute {
			backoff = time.Second
		}
		s.log.Warn("ffmpeg stopped, restarting", "err", err, "in", backoff)
		select {
		case <-ctx.Done():
			return
		case <-time.After(backoff):
		}
		backoff = min(2*backoff, 30*time.Second)
	}
}

// streamRe finds the video size in ffmpeg's input stream line, e.g.
// "Stream #0:0: Video: h264 (Main), yuvj420p(pc, bt709), 1280x720, 20 fps, …".
var streamRe = regexp.MustCompile(`Stream #0:\d+.*: Video: .*?, (\d{2,5})x(\d{2,5})`)

// maxFramesWithoutSize: frames read before giving up on ffmpeg's stream line.
const maxFramesWithoutSize = 5

func (s *Source) args() []string {
	sz := s.cfg.Size
	vf := fmt.Sprintf("fps=%g,scale=%d:%d:force_original_aspect_ratio=decrease:force_divisible_by=2,"+
		"pad=%d:%d:(ow-iw)/2:(oh-ih)/2:color=0x727272", s.cfg.FPS, sz, sz, sz, sz)
	a := []string{"-hide_banner", "-nostats", "-loglevel", "info", "-threads", "1"}
	if s.cfg.Keyframes {
		a = append(a, "-skip_frame", "nokey")
	}
	if strings.HasPrefix(s.cfg.URL, "rtsp://") || strings.HasPrefix(s.cfg.URL, "rtsps://") {
		a = append(a, "-fflags", "nobuffer", "-flags", "low_delay", "-rtsp_transport", "tcp", "-timeout", "10000000")
	} else {
		a = append(a, "-re") // a file (tests): play it at its own speed
	}
	return append(a,
		"-i", s.cfg.URL,
		"-an", "-sn", "-dn",
		"-vf", vf,
		"-pix_fmt", "rgb24", "-f", "rawvideo", "pipe:1")
}

// stderrTail collects the stream size and the last lines ffmpeg writes to stderr.
type stderrTail struct {
	mu    sync.Mutex
	lines []string
	size  [2]int
	err   error
}

func (t *stderrTail) read(r io.Reader) {
	sc := bufio.NewScanner(r)
	sc.Buffer(make([]byte, 64*1024), 1024*1024)
	for sc.Scan() {
		line := redact(sc.Text())
		t.mu.Lock()
		if t.size[0] == 0 {
			if m := streamRe.FindStringSubmatch(line); m != nil {
				t.size[0], _ = strconv.Atoi(m[1])
				t.size[1], _ = strconv.Atoi(m[2])
			}
		}
		t.lines = append(t.lines, line)
		if len(t.lines) > 5 {
			t.lines = t.lines[1:]
		}
		t.mu.Unlock()
	}
	t.mu.Lock()
	t.err = sc.Err()
	t.mu.Unlock()
	// Keep draining (after a scanner error too), so ffmpeg never blocks on a full pipe.
	_, _ = io.Copy(io.Discard, r)
}

func (t *stderrTail) wh() (w, h int) {
	t.mu.Lock()
	defer t.mu.Unlock()
	return t.size[0], t.size[1]
}

func (t *stderrTail) String() string {
	t.mu.Lock()
	defer t.mu.Unlock()
	s := strings.Join(t.lines, " | ")
	if t.err != nil {
		s += " (reading stderr: " + t.err.Error() + ")"
	}
	return s
}

func (s *Source) runOnce(ctx context.Context) error {
	cmd := exec.CommandContext(ctx, s.cfg.FFmpeg, s.args()...) //nolint:gosec // binary and URL come from the operator's config
	dieWithParent(cmd)
	stdout, err := cmd.StdoutPipe()
	if err != nil {
		return err
	}
	stderr, err := cmd.StderrPipe()
	if err != nil {
		return err
	}
	if err := cmd.Start(); err != nil {
		return err
	}
	s.setPID(cmd.Process.Pid)
	defer s.setPID(0)

	tail := &stderrTail{}
	stderrDone := make(chan struct{})
	go func() {
		defer close(stderrDone)
		tail.read(stderr)
	}()

	// The watchdog kills a stalled ffmpeg; its pipe then ends, and readFrames returns.
	got := make(chan struct{}, 1)
	readDone := make(chan struct{})
	var stalled error
	watchDone := make(chan struct{})
	go func() {
		defer close(watchDone)
		stalled = s.watch(got, readDone, func() { _ = cmd.Process.Kill() })
	}()

	readErr := s.readFrames(stdout, tail, got)
	close(readDone)
	<-watchDone
	if stalled != nil {
		readErr = stalled // rather than the "read frame: EOF" it caused
	}
	// Stop ffmpeg if it is still running (a read error, or no size), let it close its
	// pipes, and finish reading stderr before Wait: os/exec requires all reads from the
	// pipes to be done first, and the last lines hold ffmpeg's own error.
	_ = cmd.Process.Kill()
	_, _ = io.Copy(io.Discard, stdout)
	<-stderrDone
	waitErr := cmd.Wait()
	return fmt.Errorf("%w (ffmpeg: %w); ffmpeg said: %s", readErr, waitErr, tail)
}

func (s *Source) setPID(pid int) {
	s.mu.Lock()
	s.pid = pid
	s.mu.Unlock()
}

// watch kills ffmpeg (with kill) when no frame comes on got within Start of starting, or
// within Stall of the previous one, and returns why; it returns nil once done is closed.
func (s *Source) watch(got, done <-chan struct{}, kill func()) error {
	limit, first := s.cfg.Start, true
	t := time.NewTimer(limit)
	defer t.Stop()
	for {
		select {
		case <-done:
			return nil
		case <-got:
			limit, first = s.cfg.Stall, false
			t.Reset(limit)
		case <-t.C:
			err := fmt.Errorf("ffmpeg stalled: no frame for %s", limit)
			if first {
				err = fmt.Errorf("ffmpeg stalled: no first frame %s after it started", limit)
			}
			s.log.Warn(err.Error() + ", killing it")
			kill()
			return err
		}
	}
}

// readFrames publishes frames until the pipe ends, signalling each one on got (for the
// watchdog); it always returns an error.
func (s *Source) readFrames(stdout io.Reader, tail *stderrTail, got chan<- struct{}) error {
	frameSize := s.cfg.Size * s.cfg.Size * 3
	withoutSize := 0
	for {
		buf := make([]byte, frameSize)
		if _, err := io.ReadFull(stdout, buf); err != nil {
			return fmt.Errorf("read frame: %w", err)
		}
		select { // ffmpeg is alive; the watchdog needs one signal, not every frame
		case got <- struct{}{}:
		default:
		}
		w, h := tail.wh()
		if w == 0 {
			// ffmpeg logs the stream line before the first frame; if it doesn't, the
			// boxes can't be mapped back to the image, so give up rather than drop frames
			// forever.
			if withoutSize++; withoutSize >= maxFramesWithoutSize {
				return errors.New("ffmpeg didn't report the video size")
			}
			continue
		}
		s.mu.Lock()
		s.seq++
		s.latest = &Frame{Cam: s.cfg.Name, Seq: s.seq, Time: time.Now(), W: w, H: h, RGB: buf}
		s.mu.Unlock()
	}
}

// urlRe finds URLs with credentials ("scheme://user:pass@host").
var urlRe = regexp.MustCompile(`[a-zA-Z][a-zA-Z0-9+.-]*://[^\s/@]+@[^\s]*`)

// redact replaces the user info of URLs in an ffmpeg log line, so camera passwords don't
// end up in logs.
func redact(line string) string {
	return urlRe.ReplaceAllStringFunc(line, func(raw string) string {
		u, err := url.Parse(raw)
		if err != nil || u.User == nil {
			return raw
		}
		u.User = url.User("redacted")
		return u.String()
	})
}
