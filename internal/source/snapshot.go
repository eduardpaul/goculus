package source

import (
	"bytes"
	"context"
	"fmt"
	"image"
	"image/png"
	"os/exec"
	"strings"
)

// Snapshot grabs one frame of url at the camera's own size, through ffmpeg.
func Snapshot(ctx context.Context, ffmpeg, url string) (image.Image, error) {
	args := []string{"-hide_banner", "-loglevel", "error"}
	if strings.HasPrefix(url, "rtsp://") || strings.HasPrefix(url, "rtsps://") {
		args = append(args, "-rtsp_transport", "tcp", "-timeout", "10000000")
	}
	args = append(args, "-i", url, "-frames:v", "1", "-an", "-f", "image2", "-c:v", "png", "pipe:1")
	var out, errb bytes.Buffer
	cmd := exec.CommandContext(ctx, ffmpeg, args...) //nolint:gosec // binary and URL come from the operator
	cmd.Stdout, cmd.Stderr = &out, &errb
	if err := cmd.Run(); err != nil {
		return nil, fmt.Errorf("snapshot: %w: %s", err, redact(strings.TrimSpace(errb.String())))
	}
	img, err := png.Decode(&out)
	if err != nil {
		return nil, fmt.Errorf("snapshot: %w", err)
	}
	return img, nil
}
