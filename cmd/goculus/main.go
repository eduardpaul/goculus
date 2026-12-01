// Goculus is a small NVR for a few cameras on a Raspberry Pi with a Hailo accelerator.
//
//	goculus run        run the cameras of config.yaml, publishing to MQTT
//	goculus bench      run detection (and tracking) on go2rtc streams, print what it sees
//	goculus calibrate  draw a camera's ground calibration, zones and points on a frame
//	goculus version    print the version and the detector types in this build
//
// See docs/main.md.
package main

import (
	"context"
	"errors"
	"fmt"
	"io"
	"os"
	"os/signal"
	"runtime/debug"
	"strings"
	"syscall"

	"github.com/eduardpaul/goculus/internal/detect"
)

// version is set at build time (-ldflags "-X main.version=…"); otherwise it comes from
// the module's build info.
var version = ""

// errUsage marks errors in how goculus was called: exit code 2.
var errUsage = errors.New("usage")

func main() {
	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	err := run(ctx, os.Args[1:], os.Stdout, os.Stderr)
	stop()
	switch {
	case err == nil:
	case errors.Is(err, errUsage):
		fmt.Fprintln(os.Stderr, "goculus:", err)
		os.Exit(2)
	default:
		fmt.Fprintln(os.Stderr, "goculus:", err)
		os.Exit(1)
	}
}

func run(ctx context.Context, args []string, stdout, stderr io.Writer) error {
	if len(args) == 0 {
		usage(stderr)
		return fmt.Errorf("%w: no command", errUsage)
	}
	switch cmd, rest := args[0], args[1:]; cmd {
	case "bench":
		return bench(ctx, rest, stderr)
	case "calibrate":
		return calibrate(ctx, rest, stdout, stderr)
	case "run":
		return runCmd(ctx, rest, stderr)
	case "version":
		fmt.Fprintf(stdout, "goculus %s, detectors: %s\n", buildVersion(), strings.Join(detect.Types(), ", "))
		return nil
	case "help", "-h", "--help":
		usage(stdout)
		return nil
	default:
		usage(stderr)
		return fmt.Errorf("%w: unknown command %q", errUsage, cmd)
	}
}

func buildVersion() string {
	if version != "" {
		return version
	}
	if bi, ok := debug.ReadBuildInfo(); ok && bi.Main.Version != "" {
		return bi.Main.Version
	}
	return "dev"
}

func usage(w io.Writer) {
	fmt.Fprint(w, `usage: goculus <command> [flags]

commands:
  run        run every camera of the config; publish events and states to MQTT
  bench      run detection and tracking on camera streams; print tracks, events, stats
  calibrate  draw a camera's calibration (ground grid, marks), zones and points on a frame
  version    print the version and the detector types built in

Run "goculus <command> -h" for a command's flags.
`)
}
