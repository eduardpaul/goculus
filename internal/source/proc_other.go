//go:build !linux

package source

import "os/exec"

func dieWithParent(*exec.Cmd) {}
