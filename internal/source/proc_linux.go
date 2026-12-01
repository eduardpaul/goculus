package source

import (
	"os/exec"
	"syscall"
)

// dieWithParent makes the kernel kill ffmpeg if goculus dies without stopping it (a crash,
// SIGKILL), so no ffmpeg is left decoding a camera for nobody.
func dieWithParent(cmd *exec.Cmd) {
	cmd.SysProcAttr = &syscall.SysProcAttr{Pdeathsig: syscall.SIGKILL}
}
