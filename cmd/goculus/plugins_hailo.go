//go:build hailo

package main

// The Hailo detector needs libhailort (cgo): build with -tags hailo.
import _ "github.com/eduardpaul/goculus/plugins/hailo"
