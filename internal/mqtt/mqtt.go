// Package mqtt publishes goculus's events and states to an MQTT broker (see
// docs/main.md, MQTT):
//
//	<prefix>/status                    online / offline (retained, last will)
//	<prefix>/<cam>/status              {detecting, detail} (retained)
//	<prefix>/<cam>/events              each event (QoS 1)
//	<prefix>/<cam>/objects             objects in view, every frame while any (QoS 0)
//	<prefix>/<cam>/labels/<label>      one label's objects, every frame while any (QoS 0)
//	<prefix>/<cam>/zones/<zone>        occupancy, on change (retained)
//	<prefix>/<cam>/points/<point>      level, on change (retained)
//	<prefix>/<cam>/guards/<zone>       a guarded zone's alert level, on change (retained)
//
// It only publishes while connected: nothing piles up while the broker is away. Every
// retained state is kept and published again on each (re)connection, so subscribers
// always find the current one.
package mqtt

import (
	"cmp"
	"encoding/json"
	"fmt"
	"log/slog"
	"maps"
	"net/url"
	"os"
	"slices"
	"strings"
	"sync"
	"time"

	paho "github.com/eclipse/paho.mqtt.golang"

	"github.com/eduardpaul/goculus/internal/scene"
)

// Config is the broker connection.
type Config struct {
	URL      string // tcp://host:1883
	User     string
	Password string
	Prefix   string // (goculus)
	ClientID string // (goculus-<hostname>)
	Logger   *slog.Logger
}

// CameraStatus is a camera's condition, retained on <prefix>/<cam>/status.
type CameraStatus struct {
	Detecting bool   `json:"detecting"`
	Detail    string `json:"detail,omitempty"`
}

// client is the part of paho's client the publisher uses (tests fake it).
type client interface {
	Publish(topic string, qos byte, retained bool, payload any) paho.Token
	IsConnectionOpen() bool
	Disconnect(quiesce uint)
}

// Publisher publishes to the broker. It is safe for concurrent use.
type Publisher struct {
	c      client
	prefix string
	log    *slog.Logger

	mu       sync.Mutex
	retained map[string][]byte // topic → last retained payload
	cams     map[string]*camPub
}

type camPub struct {
	objects bool            // objects were in view in the last frame
	labels  map[string]bool // labels in view in the last frame
}

// Connect connects to the broker, retrying in the background until it can: goculus runs
// without a broker, and catches up when it appears.
func Connect(cfg Config) (*Publisher, error) {
	if _, err := url.Parse(cfg.URL); err != nil || cfg.URL == "" {
		return nil, fmt.Errorf("mqtt: bad url %q", cfg.URL)
	}
	p := newPublisher(nil, cfg)
	host, _ := os.Hostname()
	opts := paho.NewClientOptions().
		AddBroker(cfg.URL).
		SetClientID(cmp.Or(cfg.ClientID, "goculus-"+host)).
		SetUsername(cfg.User).
		SetPassword(cfg.Password).
		SetAutoReconnect(true).
		SetConnectRetry(true).
		SetConnectRetryInterval(5*time.Second).
		SetMaxReconnectInterval(time.Minute).
		SetWill(p.topic("status"), "offline", 1, true).
		SetOnConnectHandler(func(paho.Client) { p.connected() }).
		SetConnectionLostHandler(func(_ paho.Client, err error) { p.log.Warn("mqtt connection lost", "err", err) })
	c := paho.NewClient(opts)
	p.c = c
	c.Connect() // with ConnectRetry it keeps trying in the background
	return p, nil
}

func newPublisher(c client, cfg Config) *Publisher {
	return &Publisher{
		c: c, prefix: cmp.Or(cfg.Prefix, "goculus"), log: cmp.Or(cfg.Logger, slog.Default()),
		retained: map[string][]byte{}, cams: map[string]*camPub{},
	}
}

// connected (re)publishes online and every retained state.
func (p *Publisher) connected() {
	p.log.Info("mqtt connected")
	p.c.Publish(p.topic("status"), 1, true, "online")
	p.mu.Lock()
	states := maps.Clone(p.retained)
	p.mu.Unlock()
	for _, topic := range slices.Sorted(maps.Keys(states)) {
		p.c.Publish(topic, 1, true, states[topic])
	}
}

func (p *Publisher) topic(parts ...string) string {
	return p.prefix + "/" + strings.Join(parts, "/")
}

// TopicName makes a name safe for a topic level: no wildcards or separators, and spaces
// as underscores ("teddy bear" → "teddy_bear").
func TopicName(s string) string {
	return strings.NewReplacer("/", "_", "+", "_", "#", "_", " ", "_").Replace(s)
}

// publish sends v as JSON; retained payloads are also kept for reconnections.
func (p *Publisher) publish(topic string, qos byte, retain bool, v any) {
	b, err := json.Marshal(v)
	if err != nil {
		p.log.Error("mqtt: can't encode", "topic", topic, "err", err)
		return
	}
	if retain {
		p.mu.Lock()
		p.retained[topic] = b
		p.mu.Unlock()
	}
	if p.c.IsConnectionOpen() {
		p.c.Publish(topic, qos, retain, b)
	}
}

// CameraStatus publishes a camera's status (retained).
func (p *Publisher) CameraStatus(cam string, st CameraStatus) {
	p.publish(p.topic(TopicName(cam), "status"), 1, true, st)
}

// Frame publishes what one frame of a camera's scene produced.
func (p *Publisher) Frame(cam string, out scene.Output) {
	c := TopicName(cam)
	for _, e := range out.Events {
		p.publish(p.topic(c, "events"), 1, false, e)
	}
	for _, z := range out.Zones {
		p.publish(p.topic(c, "zones", TopicName(z.Zone)), 1, true, z.Counts)
	}
	for _, pt := range out.Points {
		p.publish(p.topic(c, "points", TopicName(pt.Point)), 1, true, pt)
	}
	for _, g := range out.Guards {
		p.publish(p.topic(c, "guards", TopicName(g.Zone)), 1, true, g)
	}

	p.mu.Lock()
	cp := p.cams[cam]
	if cp == nil {
		cp = &camPub{labels: map[string]bool{}}
		p.cams[cam] = cp
	}
	sendObjects := len(out.Objects) > 0 || cp.objects // one empty list when the view empties
	cp.objects = len(out.Objects) > 0
	byLabel := out.Labels()
	var gone []string
	for l := range cp.labels {
		if _, ok := byLabel[l]; !ok {
			gone = append(gone, l)
		}
	}
	cp.labels = map[string]bool{}
	for l := range byLabel {
		cp.labels[l] = true
	}
	p.mu.Unlock()

	if sendObjects {
		p.publish(p.topic(c, "objects"), 0, false, nonNil(out.Objects))
	}
	for _, l := range slices.Sorted(maps.Keys(byLabel)) {
		p.publish(p.topic(c, "labels", TopicName(l)), 0, false, byLabel[l])
	}
	slices.Sort(gone)
	for _, l := range gone {
		p.publish(p.topic(c, "labels", TopicName(l)), 0, false, []scene.Object{})
	}
}

func nonNil(objs []scene.Object) []scene.Object {
	if objs == nil {
		return []scene.Object{}
	}
	return objs
}

// Close publishes offline and disconnects (the last will covers crashes).
func (p *Publisher) Close() {
	if p.c.IsConnectionOpen() {
		p.c.Publish(p.topic("status"), 1, true, "offline").WaitTimeout(2 * time.Second)
	}
	p.c.Disconnect(500)
}
