package mqtt

import (
	"encoding/json"
	"sync"
	"testing"
	"time"

	paho "github.com/eclipse/paho.mqtt.golang"

	"github.com/eduardpaul/goculus/internal/scene"
)

type msg struct {
	topic    string
	qos      byte
	retained bool
	payload  string
}

type fakeClient struct {
	mu   sync.Mutex
	open bool
	sent []msg
}

type doneToken struct{}

func (doneToken) Wait() bool                     { return true }
func (doneToken) WaitTimeout(time.Duration) bool { return true }
func (doneToken) Done() <-chan struct{}          { c := make(chan struct{}); close(c); return c }
func (doneToken) Error() error                   { return nil }

func (f *fakeClient) Publish(topic string, qos byte, retained bool, payload any) paho.Token {
	f.mu.Lock()
	defer f.mu.Unlock()
	var s string
	switch v := payload.(type) {
	case string:
		s = v
	case []byte:
		s = string(v)
	}
	f.sent = append(f.sent, msg{topic, qos, retained, s})
	return doneToken{}
}
func (f *fakeClient) IsConnectionOpen() bool { f.mu.Lock(); defer f.mu.Unlock(); return f.open }
func (f *fakeClient) Disconnect(uint)        {}

func (f *fakeClient) take() []msg {
	f.mu.Lock()
	defer f.mu.Unlock()
	s := f.sent
	f.sent = nil
	return s
}

func topics(ms []msg) []string {
	var out []string
	for _, m := range ms {
		out = append(out, m.topic)
	}
	return out
}

func TestFrame(t *testing.T) {
	t.Parallel()
	fc := &fakeClient{open: true}
	p := newPublisher(fc, Config{Prefix: "goculus"})
	cat := scene.Object{ID: 3, Label: "cat", X: 0.5, Y: 0.6}
	p.Frame("back yard", scene.Output{
		Events:  []scene.Event{{Type: scene.EventZoneEnter, Cam: "back yard", ID: 3, Label: "cat", Zone: "lawn"}},
		Objects: []scene.Object{cat, {ID: 4, Label: "teddy bear"}},
		Zones:   []scene.ZoneState{{Zone: "lawn", Counts: map[string]int{"cat": 1}}},
		Points:  []scene.PointState{{Point: "light_1", Level: 0.8, ID: 3}},
		Guards:  []scene.GuardState{{Zone: "pool", Level: "warning", ID: 5}},
	})
	got := fc.take()
	want := []string{
		"goculus/back_yard/events", "goculus/back_yard/zones/lawn", "goculus/back_yard/points/light_1",
		"goculus/back_yard/guards/pool", "goculus/back_yard/objects", "goculus/back_yard/labels/cat", "goculus/back_yard/labels/teddy_bear",
	}
	if ts := topics(got); len(ts) != len(want) {
		t.Fatalf("topics %v, want %v", ts, want)
	}
	for i, m := range got {
		if m.topic != want[i] {
			t.Fatalf("topic %d %s, want %s", i, m.topic, want[i])
		}
	}
	if !got[1].retained || !got[2].retained || !got[3].retained || got[4].retained || got[0].qos != 1 || got[3].qos != 1 || got[4].qos != 0 {
		t.Fatalf("retain/qos %+v", got)
	}
	if got[3].payload != `{"zone":"pool","level":"warning","id":5}` {
		t.Fatalf("guards/pool payload %s", got[3].payload)
	}
	var cats []scene.Object
	if err := json.Unmarshal([]byte(got[5].payload), &cats); err != nil || len(cats) != 1 || cats[0].ID != 3 {
		t.Fatalf("labels/cat payload %s", got[5].payload)
	}

	// Next frame: the cat is gone, the bear stays → labels/cat gets one empty list.
	p.Frame("back yard", scene.Output{Objects: []scene.Object{{ID: 4, Label: "teddy bear"}}})
	got = fc.take()
	if ts := topics(got); len(ts) != 3 || ts[2] != "goculus/back_yard/labels/cat" || got[2].payload != "[]" {
		t.Fatalf("after the cat left: %+v", got)
	}
	// Then nothing in view: objects [] and labels/teddy_bear [] once, then silence.
	p.Frame("back yard", scene.Output{})
	got = fc.take()
	if len(got) != 2 || got[0].payload != "[]" || got[1].payload != "[]" {
		t.Fatalf("view emptied: %+v", got)
	}
	p.Frame("back yard", scene.Output{})
	if got = fc.take(); len(got) != 0 {
		t.Fatalf("empty view keeps publishing: %+v", got)
	}
}

func TestOfflineThenReconnect(t *testing.T) {
	t.Parallel()
	fc := &fakeClient{open: false}
	p := newPublisher(fc, Config{})
	p.Frame("door", scene.Output{
		Events: []scene.Event{{Type: scene.EventObjectStart}},
		Zones:  []scene.ZoneState{{Zone: "street", Counts: map[string]int{"car": 2}}},
	})
	p.CameraStatus("door", CameraStatus{Detecting: true, Detail: "hailo"})
	if got := fc.take(); len(got) != 0 {
		t.Fatalf("published while disconnected: %+v", got)
	}
	fc.mu.Lock()
	fc.open = true
	fc.mu.Unlock()
	p.connected()
	got := fc.take()
	// online first, then the retained states (sorted by topic); the event is not replayed
	if ts := topics(got); len(ts) != 3 || ts[0] != "goculus/status" || got[0].payload != "online" ||
		ts[1] != "goculus/door/status" || ts[2] != "goculus/door/zones/street" || !got[2].retained {
		t.Fatalf("on connect: %+v", got)
	}
}

func TestTopicName(t *testing.T) {
	t.Parallel()
	if got := TopicName("a/b+c#d e"); got != "a_b_c_d_e" {
		t.Fatal(got)
	}
}
