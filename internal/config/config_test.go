package config

import (
	"math"
	"os"
	"path/filepath"
	"strings"
	"testing"
	"time"

	"gopkg.in/yaml.v3"
)

const sample = `
go2rtc: rtsp://127.0.0.1:8554
mqtt: {url: tcp://127.0.0.1:1883, prefix: goculus}
detector: {type: hailo, model: /models/yolo26m.hef, fps: 5, stall: 30s}
track: {max_lost: 4s, gate: 9.21}
cameras:
  front_door:
    detect: front_door
    labels: [person, car]
    zones:
      street:
        polygon: [[0,0.48],[1,0.45],[1,0.78],[0,0.70]]
        labels: [car]
        stationary: 30s
  backyard:
    detect: backyard
    ground:
      - {image: [0.08, 0.95], ground: [0, 0]}
      - {image: [0.93, 0.96], ground: [6, 0]}
      - {image: [0.78, 0.42], ground: [6, 9]}
      - {image: [0.21, 0.43], ground: [0, 9]}
    points:
      light_1: {ground: [1, 1], radius: 2.5, lead: 1s, hold: 8s}
      gate: {at: [0.5, 0.45], radius: 1}
`

func TestParse(t *testing.T) {
	t.Parallel()
	f, err := Parse([]byte(sample))
	if err != nil {
		t.Fatal(err)
	}
	if f.Detector.Stall != 30*time.Second {
		t.Fatalf("stall %s", f.Detector.Stall)
	}
	if got := f.CameraNames(); len(got) != 2 || got[0] != "backyard" {
		t.Fatalf("cameras %v", got)
	}
	sc := f.Cameras["front_door"].Scene("front_door", 16.0/9)
	if len(sc.Zones) != 1 || sc.Zones[0].Stationary != 30*time.Second || len(sc.Zones[0].Polygon) != 4 {
		t.Fatalf("zones %+v", sc.Zones)
	}
	yard := f.Cameras["backyard"].Scene("backyard", 0)
	if len(yard.Ground) != 4 || len(yard.Points) != 2 || yard.Points[1].Ground == nil || yard.Points[1].Hold != 8*time.Second {
		t.Fatalf("backyard %+v", yard)
	}
	tc := f.Tracker(5)
	if tc.MaxLost != 4*time.Second || tc.Gate != 9.21 || !tc.Occlusion {
		t.Fatalf("tracker %+v", tc)
	}
}

func TestParseErrors(t *testing.T) {
	t.Parallel()
	tests := map[string]string{
		"unknown key":    "cameras: {a: {detect: x, zonez: {}}}",
		"bad label":      "cameras: {a: {labels: [unicorn]}}",
		"bad polygon":    "cameras: {a: {zones: {z: {polygon: [[0,0],[1,1]]}}}}",
		"bad duration":   "track: {max_lost: soon}",
		"ground point":   "cameras: {a: {points: {p: {ground: [1, 1], radius: 1}}}}",
		"negative gate":  "track: {gate: -1}",
		"topic name":     "cameras: {a: {zones: {'x/y': {polygon: [[0,0],[1,0],[1,1]]}}}}",
		"decode":         "detector: {decode: sometimes}",
		"negative stall": "detector: {stall: -5s}",
		"two passwords":  "mqtt: {password: a, password_file: /run/secrets/x}",
		"guard no person": "cameras: {a: {ground: [{image: [0.08, 0.95], ground: [0, 0]}, {image: [0.93, 0.96], ground: [6, 0]}, " +
			"{image: [0.78, 0.42], ground: [6, 9]}, {image: [0.21, 0.43], ground: [0, 9]}], " +
			"zones: {z: {ground: [[1,5],[3,5],[3,8]], labels: [dog], guard: {warning: {within: 1m}}}}}}",
	}
	for _, d := range []string{"1,5m", "5ft", "250mm", "2 metres", "m", "nan", "1.5.2m"} {
		tests["distance "+d] = "cameras: {a: {zones: {z: {polygon: [[0,0],[1,0],[1,1]], guard: {warning: {within: '" + d + "'}}}}}}"
	}
	for name, y := range tests {
		if _, err := Parse([]byte(y)); err == nil {
			t.Errorf("%s: accepted", name)
		} else if !strings.Contains(err.Error(), "config") {
			t.Errorf("%s: %v", name, err)
		}
	}
}

func TestStreamURLAndLabels(t *testing.T) {
	t.Parallel()
	f, err := Parse([]byte(sample))
	if err != nil {
		t.Fatal(err)
	}
	if got := f.StreamURL("backyard"); got != "rtsp://127.0.0.1:8554/backyard" {
		t.Fatal(got)
	}
	if got := f.StreamURL("rtsp://cam/x"); got != "rtsp://cam/x" {
		t.Fatal(got)
	}
	if got := f.Labels(); got != nil { // backyard follows every label
		t.Fatalf("labels %v", got)
	}
	f.Cameras["backyard"] = Camera{Labels: []string{"person", "cat"}}
	if got := f.Labels(); strings.Join(got, ",") != "person,cat,car" {
		t.Fatalf("labels %v", got)
	}
}

// The documented example in the repository root must stay valid.
func TestExampleConfig(t *testing.T) {
	t.Parallel()
	f, err := Load("../../config.example.yaml")
	if err != nil {
		t.Fatal(err)
	}
	if len(f.Cameras) != 2 || len(f.Cameras["backyard"].Points) != 5 || f.Cameras["backyard"].Points["pool_light"].Area == nil {
		t.Fatalf("example: %+v", f.Cameras)
	}
}

func TestMQTTSecret(t *testing.T) {
	t.Parallel()
	p := filepath.Join(t.TempDir(), "mqtt_password")
	if err := os.WriteFile(p, []byte("s3cret\n"), 0o600); err != nil {
		t.Fatal(err)
	}
	if got, err := (MQTT{PasswordFile: p}).Secret(); err != nil || got != "s3cret" {
		t.Fatalf("file: %q %v", got, err)
	}
	if got, _ := (MQTT{Password: "inline"}).Secret(); got != "inline" {
		t.Fatal(got)
	}
	if _, err := (MQTT{PasswordFile: "/nonexistent"}).Secret(); err == nil {
		t.Fatal("missing file accepted")
	}
}

func TestMetres(t *testing.T) {
	t.Parallel()
	for in, want := range map[string]Metres{"3": 3, "2.5": 2.5, "'3m'": 3, "' 2.5 m '": 2.5, "'150cm'": 1.5, "0": 0, "'0.4m'": 0.4} {
		var m Metres
		if err := yaml.Unmarshal([]byte(in), &m); err != nil || math.Abs(float64(m-want)) > 1e-9 {
			t.Errorf("%s: %v, %v; want %v", in, m, err, want)
		}
	}
}
