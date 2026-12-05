# goculus: design

**A small NVR for a few cameras on a Raspberry Pi 5 with a Hailo accelerator.** It keeps
a rolling recording of every camera, cuts clips from it on demand, finds people and
pets, follows them across frames, knows which zone they are in, and tells your
automation (MQTT, WebSocket, Node‑RED) when something happens.

Cameras come from **go2rtc**, which handles the camera protocols, restreaming,
WebRTC and HomeKit. goculus reads go2rtc's RTSP restreams and does the rest.

Status: early. Detection (Hailo‑8), tracking and `goculus bench` work on a Pi 5 (numbers
below); the recorder, zones, events and API are designed but not built.

## What it is and isn't

It is:

- **Continuous recording** of every camera into a rolling buffer (default 12 h), with no
  re-encoding, so it costs almost no CPU.
- **Clips on demand:** "from 5 s before the doorbell press to 10 s after", either as a
  small silent MP4 for chat apps or in original quality with audio. Ranges can be
  **kept** outside the rolling buffer.
- **Detection** of people and pets (COCO person/cat/dog by default) with a pluggable
  detector. The first one is the Hailo‑8.
- **Tracking:** every object gets an ID that lasts while it is in view, with its
  position (where it stands), its speed, and how long it has been there.
- **Zones:** polygons per camera, with enter/leave events and live occupancy.
- **Events out** on MQTT and a WebSocket, plus an HTTP API, a minimal web page, and
  Node‑RED nodes.

It isn't:

- **A Frigate replacement.** There's no review timeline, object database, face or plate
  recognition, semantic search, or audio detection. Decisions ("send this clip to
  Telegram", "turn the light on") live in your automation, not here.
- **A camera gateway.** go2rtc does that.
- **A multi-node or cloud system.** One machine, a handful of cameras (designed for
  about 3–6).

## Shape

One Go binary, one `config.yaml`, in the same style as
[gocalis](https://github.com/eduardpaul/gocalis): small internal packages behind
interfaces, plugins compiled in and switched on from the config, an HTTP + WebSocket
control plane, MQTT, embedded web assets, and a Node‑RED package.

```
                         go2rtc (RTSP restreams)
              ┌─────────────────┴───────────────────┐
     <cam> main stream                       <cam> substream
              │                                     │
   ┌──────────▼──────────┐            ┌─────────────▼──────────────┐
   │ recorder            │            │ frame source (per camera)  │
   │ ffmpeg -c copy      │            │ ffmpeg: decode, fps, scale,│
   │ 10 s .ts segments   │            │ letterbox → raw RGB pipe   │
   │ rolling 12 h, keep  │            └─────────────┬──────────────┘
   └──────────┬──────────┘                          │ latest frame per camera
              │                       ┌─────────────▼──────────────┐
   ┌──────────▼──────────┐            │ batcher: one frame per     │
   │ clips               │            │ camera per tick            │
   │ /clip  /keep        │            └─────────────┬──────────────┘
   └──────────┬──────────┘            ┌─────────────▼──────────────┐
              │                       │ detector plugin            │
              │                       │ (hailo: go-hailort)        │
              │                       └─────────────┬──────────────┘
              │                                     │ boxes per frame
              │                       ┌─────────────▼──────────────┐
              │                       │ tracker (ByteTrack + gate) │
              │                       │ → zones → events           │
              │                       └─────────────┬──────────────┘
              │                                     │
   ┌──────────▼─────────────────────────────────────▼───────────┐
   │ control plane: HTTP API · WebSocket events · MQTT · web    │
   └────────────────────────────────────────────────────────────┘
```

### Process model and isolation

The recorder is the part that must not stop. Detection runs native code (libhailort)
that can fail on its own.

- Each camera's recorder and each frame source is its **own ffmpeg process**,
  supervised by goculus with restart and backoff. A camera dropping, or ffmpeg
  crashing, affects only that camera's process.
- The detector runs in goculus's process. A detector **error** restarts the detection
  pipeline, while recording continues. A detector **crash** (a segfault in native code)
  would take the whole process down, so:
- **Roles.** The same binary runs as `goculus run` (everything) or as
  `goculus run --role record` / `--role detect`. A deployment that wants hard isolation
  runs two containers from one image. Both roles read the same config. The clip API
  lives in the record role; events and zones in the detect role. Home setups can start
  with one process.

### Packages

```
goculus/
├── cmd/goculus/            # CLI: run [--role], check (validate config), version, bench
├── internal/
│   ├── config/             # config.yaml: load, defaults, validation, reload
│   ├── supervise/          # run/restart child processes and loops with backoff
│   ├── source/             # frame source: ffmpeg → raw RGB frames, latest-frame slot
│   ├── recorder/           # segment writer per camera, purge, watchdog
│   ├── clip/               # cut and encode clips from segments; keep
│   ├── detect/             # Detector interface, Det type, letterbox, COCO labels
│   ├── pipeline/           # batching across cameras, detector → tracker → zones
│   ├── track/              # ByteTrack (Kalman, Hungarian, gating)
│   ├── geom/               # polygons, homography (image ↔ ground)
│   ├── scene/              # per camera: positions, motion, zones, points, events
│   ├── overlay/            # drawing on frames (calibrate, snapshots, web)
│   ├── dump/               # recorded detections (trackreplay)
│   ├── mqtt/               # MQTT transport (events, retained state, LWT)
│   ├── server/             # HTTP API + WebSocket events
│   ├── web/                # embedded static page (go:embed), no build step
│   └── plugin/             # plugin registry (as in gocalis)
├── plugins/
│   └── hailo/              # detector plugin, //go:build hailo, uses go-hailort
├── node-red-contrib-goculus/
├── tools/
│   └── trackreplay/        # run the tracker over recorded detections
├── scripts/
│   └── models.sh           # download HEFs (models are not in the repo)
├── Dockerfile              # stages: build, test, runtime; HAILORT_VERSION build arg
├── docker-compose.yaml
├── config.yaml             # documented example
└── docs/main.md
```

## Plugins

As in gocalis, a plugin is a Go package that registers a type from `init`, is linked
in by a blank import in `cmd/goculus`, and is selected by `type:` in the config. Go has
no practical runtime plugin loading, so plugins are compiled in. Plugins that need native
libraries sit behind a **build tag**, so the default build stays pure Go:

```go
// cmd/goculus/plugins_hailo.go
//go:build hailo

package main

import _ "github.com/eduardpaul/goculus/plugins/hailo"
```

Two images: `goculus` (no detector plugins that need native code) and
`goculus:hailo`.

The first plugin kind is the **detector**:

```go
// internal/detect
type Detector interface {
    // Input is the frame the detector wants: square side in pixels (frames come
    // letterboxed to Size×Size RGB24) and frames per call.
    Input() InputSpec // {Size int; Batch int}
    // Detect runs a batch (len ≤ Batch) and returns, per frame, detections normalized
    // to the model input with score ≥ minScore. Only classes with keep[c] true are
    // returned (nil keeps all). ctx is checked before the frames go to the device; a
    // call already running isn't interrupted.
    Detect(ctx context.Context, frames [][]byte, minScore float32, keep map[int]bool) ([][]Det, error)
    fmt.Stringer // one line on what is loaded, for logs
    io.Closer
}
```

Implementations must be safe for concurrent use. Plugins register a factory
(`detect.Register("hailo", …)`) from `init`; `detect.New(detect.Config{Type, Model,
Batch})` builds one.

The interface is deliberately narrow: frames in, boxes out. It could later move out of
process (a sidecar streaming boxes over a Unix socket) without the core changing.
`trackreplay`, which feeds recorded boxes to the tracker, already works on that
boundary.

**plugins/hailo** opens the HEF with go-hailort, uses the camera count as the batch for
multi-context models, and picks the decoder from the model's outputs: NMS by class
(YOLOv8/11) or raw YOLO26 (raw outputs must be FLOAT32 NHWC). Setting the NMS threshold
and running the batch happen under one lock, so concurrent callers with different
thresholds don't affect each other.

## Recording

Per camera, one ffmpeg copying the main stream into 10 s MPEG‑TS segments:

```
ffmpeg -rtsp_transport tcp -i rtsp://<go2rtc>/<cam>_hd -map 0 -c copy \
  -f segment -segment_time 10 -segment_format mpegts -reset_timestamps 1 \
  -strftime 1 <dir>/<cam>/%Y%m%d/%H%M%S.ts
```

- **MPEG‑TS, not MP4:** a segment is readable while still being written (the "now" end
  of a clip), survives a crash without a broken index, and segments join by plain
  concatenation. Audio is kept as it arrives.
- **Retention:** every minute, delete segments older than `retain` (12 h).
- **Watchdog:** no new segment for 30 s → restart that ffmpeg, raise
  `recording: stalled` on the camera's status (retained on MQTT), `ok` when it's back.
- **Resolution:** record the camera's native main stream. Stream copy costs only disk;
  downscaling would mean re-encoding, and the Pi 5 has no H.264 encoder. At
  2–3 Mbps 1080p is about 11–16 GB per camera per 12 h.
- **Time:** segment files are named by wall-clock start. A per-camera `latency` shifts
  clip ranges to cover the 1–2 s that restreams arrive late.

### Clips and keep

| call | does |
|---|---|
| `GET /api/clip?cam=&start=&end=&format=anim` | Silent H.264 MP4, 480 px wide (~1 MB for 15 s), which chat apps show like a GIF. The only path that decodes and re-encodes: seconds of CPU per clip. |
| `GET /api/clip?…&format=mp4` | Original quality with audio, stream copy, instant. |
| `POST /api/keep?cam=&start=&end=&note=` | Copy the range out of the rolling buffer into `keep/`, never purged by retention. |
| `GET /api/recordings?cam=` | Hours available, kept clips. |

`start`/`end` take epoch seconds or RFC 3339. A clip ending in the future waits for it
(plus one segment), so an automation can ask right after the event.

## Detection pipeline

### Frames

One ffmpeg per camera reads the **substream** from go2rtc and writes raw frames to a
pipe:

```
-vf fps=5,scale=640:640:force_original_aspect_ratio=decrease:force_divisible_by=2,
    pad=640:640:(ow-iw)/2:(oh-ih)/2:color=0x727272
-pix_fmt rgb24 -f rawvideo pipe:1     (with -threads 1)
```

- Go never decodes or scales; it reads fixed-size frames. The camera's own size comes
  from ffmpeg's stream line and is used to undo the letterbox.
- **Latest frame wins.** Each camera keeps only its newest frame, so a slow detector
  never builds up latency.
- The Pi 5 has no H.264 hardware decoder, so **decoding is the main CPU cost**. Use
  small substreams (640×360/480). `decode: keyframes` decodes only I-frames
  (`-skip_frame nokey`): with the camera's I-frame interval at 0.5–1 s that's 1–2 fps
  for about a quarter of the CPU.
- **Stall watchdog.** ffmpeg is restarted (with the same backoff as when it exits) when
  it sends no frame for `detector.stall` (20 s; its first frame may take 20 s more:
  connecting, probing, waiting for an I-frame). ffmpeg can stay connected to go2rtc and
  wait forever: when a camera restarted, go2rtc had it back within a minute but the
  ffmpeg reading its restream got nothing for 16 minutes, and its `-timeout` never fired.
- **Blind cameras.** A camera without frames for 10 s is reported not detecting, and gets
  empty updates (at its fps) until frames come back: its tracks end at once, its zones
  empty, and held point levels and guard alerts run out as for an empty view. These
  events carry `reason: no_frames`. Otherwise a blind camera keeps its last objects and
  states: a person standing in a zone when the stream stopped would stay there. A guard
  alert on a blind camera clears too, so a safety alarm must watch the camera's status.

### Batching

Each tick (half the frame interval), the batcher takes the newest unseen frame of every
camera and sends them to the detector together, up to the detector's batch size. For
multi-context models that's what makes three cameras at 5 fps fit (see go-hailort's
measurements).

### Tracking

YOLO-style detectors answer "what is in this frame" with no memory. `internal/track`
links frames: each object gets an ID, survives short misses, and starts and ends
explicitly. It is **ByteTrack**:

1. Predict every track (Kalman filter: centre, aspect, height and their velocities).
2. Match tracks to **high-score** detections (≥ 0.5) by IoU fused with score.
3. Match the tracks still unmatched to **low-score** detections (0.1–0.5). A half-hidden
   person scores low; this keeps their track. Low detections never start tracks.
4. Unmatched tracks become **lost**; lost longer than `max_lost` (3 s) → **ended**.
5. Leftover high detections confirm tracks seen once before; a confirmed track gets its
   ID and a **started** event. A one-frame false positive never gets an ID.
6. New tracks from high detections ≥ 0.6.

Assignment is Hungarian, padded like ByteTrack's `lapjv(cost_limit)`. The detector runs
with a 0.1 threshold so step 3 has its low-score detections.

Departures from the reference, and why:

- **Real time.** The Kalman step comes from frame timestamps, so dropped frames and
  keyframe-only decoding still move boxes the right amount; `max_lost` is a duration.
  Velocity noise is 1/80 instead of 1/160, because ByteTrack was tuned at 30 fps and
  objects change speed more between frames at 5 fps.
- **IDs at confirmation**, so they don't skip.
- **Same class only:** a person track can't take a cat's detection. Cat/dog confusion at
  night may call for grouping pet classes; that's a config option.
- **Square units.** Boxes are normalized per axis; the tracker scales x by the camera's
  aspect so the Kalman noise means the same horizontally and vertically.
- **Passing occluders: gate + occlusion handling (on by default).** On a street camera, a
  car driving past cost the parked cars behind it their IDs, in two ways:
  - *Theft:* while the passing car covers a parked one, the parked track matches the
    passing car's box, follows it out of the image and expires. Fix: DeepSORT's
    Mahalanobis **gate** on position (`Gate`, χ² 9.21): a track that has been still for
    long is certain of its place and can't jump. The Kalman noise scales with box height,
    so the gate bites on wide, short boxes (cars), which can slide 40 % of their width and
    still match by IoU; for tall boxes (people) IoU is already the stricter test.
  - *Drift:* the passing car first hides the parked car's **lower part**. The detector
    still sees the parked car, so the detections are right, but their bottom edge is the
    passing car's top: the box shrinks from below, the foot point "rises", the track
    learns that motion, drifts while the car is fully hidden, and the car reappears under
    a new ID. Fix (`Occlusion`): a detection is **covered from below** when another one
    overlaps at least a tenth of its width, reaches lower in the image (closer) and spans
    or meets its bottom edge. If it is also more than 10 % shorter than the track's last
    uncovered size, the box keeps that size and hangs from the detection's top edge
    (the size velocity is zeroed); the track is marked `Occluded` (its foot point is
    estimated). This also keeps the feet of someone walking behind a parked car where
    they are.
  - Anchoring uses the last **uncovered** size, not the Kalman prediction (which carries
    its own growth and would confirm it), and stops after `MaxOccluded` (3 s): a big box
    in the foreground covers the bottoms of many boxes behind it without hiding them, and
    a size learned wrongly must not stick.
  - Replayed on 25 minutes of the doorbell camera (four parked cars, eight cars and three
    people passing; `tools/trackreplay`), counting ID switches of parked cars: neither fix
    2, gate only 3, occlusion only 3, **both 0**: every parked car kept its ID for the
    25 minutes, with its foot point within 0.001 of its detection's. The fixes are
    complementary: the gate stops theft, occlusion handling stops drift, and either alone
    lets the other failure through. Tests: `TestGateRejectsJump`,
    `TestOccludedFromBelowKeepsTrack` (the real sequence), `TestWalkingBehindCar`,
    `TestAnchoringEnds`.

- **People change shape and speed; cars don't (on by default).** The backyard scenario
  (see Synthetic scenes) broke the tracker in ways the street never did:
  - *Posture:* someone crouching halves their box and drops its centre by a quarter of
    their height in a frame; the centre gate refused it, the track ended and the new one
    knew nothing (an adult cleaning the pool became an undecided person, and an alarm).
    The gate now takes the smaller of the **centre** and **foot** distances: the feet
    stay put through a crouch, the centre stays put when a box's bottom is cut by an
    overlap. Both include x, so a box sliding onto a neighbour is still refused.
  - *Sudden starts:* a track that stood still is sure of its place to a few pixels; a
    child breaking into a run (0.4 of their height per frame at 5 fps) leaves the gate in
    one frame. `GateSlack` adds a position uncertainty of 0.15 × the box height, **for
    people and animals only**: a car can't jump like that, and a parked car must keep
    refusing boxes passing in front (with slack on cars, the street replay's ID switches
    come back).
  - *Tiny boxes:* the Kalman noise is relative to the box height, while a detector's
    jitter is a few pixels whatever the size: a toddler 15 px tall far across the lawn
    jittered out of their own gate. `GateFloor` adds an absolute 0.005 (of the image
    height).
  - *No overlap:* fast movers' boxes don't overlap from frame to frame. **Far matching**
    (`FarMatch` 0.8) gives tracks and high detections IoU left unmatched a second chance
    by foot distance relative to the track's height, within the gate, if the box's height
    changed less than ×1.5 (a fragment cut by an overlap doesn't qualify). Lost tracks
    take part only for people and animals (one missed detection of someone walking): a
    lost parked car's gate has grown while it was hidden.
  - Results: the backyard's six people went from 28–29 tracks to 6 (three seeds of
    detector noise), with the street still at 0 ID switches. Tests:
    `TestStandingStartRun`, `TestCrouchKeepsID`, `TestTinyJitterKeepsID` (each fails
    with its fix off), `TestBackyard` (end to end).

Known limit: an object fully hidden for longer than `max_lost` (someone walking behind a
parked van) comes back with a new ID. Bridging that needs appearance re-identification,
which is out of scope. For people the scene softens it: a new person track that starts
where a person was lost or ended moments ago **continues** them (see People).

## Scene: zones, points and events

The tracker says *what* is where; the **scene** (`internal/scene`, one per camera) says
what that means: which zone an object is in, whether it is moving or parked, how close it
is to the places you care about, and what changed. Decisions stay outside (Node‑RED):
goculus doesn't know you're away or which bulb is which.

Two uses shaped it:

- **Someone parks in the street while we're away.** "Parks" is a change of state: a car
  that was seen *moving* stops in the street zone and stays. Cars already parked when
  goculus starts (or restarts, which gives them new IDs) must not count.
  → `zone.stationary` with `arrived: true`. Node‑RED checks presence and asks gocalis to
  say something.
- **Backyard lights follow people.** Needs continuous position and speed per person,
  real distances (not pixels, which perspective distorts), anticipation (light the lamp
  *ahead* of someone walking, more ahead the faster they go), and inertia (don't flicker
  when someone stops or is briefly hidden), for one or several people at once.
  → **points** with a `level` 0–1 and an `eta`; Node‑RED maps points to bulbs and fades
  with the Zigbee transition time (`eta` is a good transition).

### Positions: foot point, and the ground

- An object's **position** is its **foot point**: the bottom centre of the box, where a
  person, a pet or a car touches the ground. When the tracker marks a track `Occluded`,
  the foot is estimated (see Tracking) and events say so.
- **Ground calibration (optional, per camera):** marks on the ground with their image
  positions and their positions in metres (`ground:`). goculus fits a homography and maps
  every foot point to the ground plane: every object then has `ground: {x, y}` in metres,
  and distances, radii and speeds are in metres and m/s, the same near the camera and far
  from it. See Calibration below.
- Without calibration, positions are image coordinates and speeds are in **box heights
  per second** (an object's own size is a rough local scale). Fine for zones and
  parking; points need the ground for even distances.

### Calibration

- **One frame for the whole site.** Choose an origin and axes once (say the corner by the
  back door, x along the house wall, y into the garden) and calibrate every camera into
  it. Positions from different cameras are then comparable (and can be merged later),
  and points like lights are placed by **measuring them in the garden** (`ground: [x, y]`
  in metres), not by clicking on an image.
- **Marks:** 5 or more points on the ground you can see, spread over the area, no three in
  a line: tile corners (count tiles × tile size), the corners of a lawn or patio, posts,
  chalk marks or cones measured with a tape. Four always fit exactly, so a mismeasured
  one can't show; with five or more the fit is least squares and a bad mark stands out.
- **Lens:** a wide lens bends straight lines, and positions near the edges come out
  tens of centimetres off (on the synthetic backyard with a strong lens: 18 cm typical,
  51 cm worst). `lens: {lines: …}`: 4 or more lines that are straight in the world (fence
  tops, pool edges, tile joints), ~15 points each, spread over the picture. goculus fits
  radial distortion (K1, and K2 when it makes the lines clearly straighter) by making them
  straight, measured in the camera's own pixels (measured after undistortion, a stronger
  correction always looks straighter: it stretches the edges); every image point is then
  undistorted before the ground calibration and the heights (marks and verticals
  included). Same yard, same lens: 2.0 cm typical, 4.1 cm worst. Points per line matter
  most: with 15 points the coefficients come out right even at 1 px clicking error;
  with 8 points of 1 px, K1 is off by a quarter. Ground marks don't help fit the lens
  (tested). Beyond the clicked lines the model holds to its reach (`Lens.Reach`; a
  polynomial strong enough for a wide lens folds somewhere past the image's corners);
  calibrate says when the corners are beyond it.
- **The calibration page: `goculus calibrate -serve :8099 -config … -cam name=url`**
  serves a page (embedded, no build) with the camera's picture: click ground marks (and
  type their metres), things of known height (foot, top, height), and straight lines;
  zoom with the wheel, a loupe shows the pixels under the cursor, points can be dragged,
  undone and deleted; clicks are kept in the browser. **Lines take 3 clicks** (start,
  middle, end; one more where an edge bends a lot): the clicks guide a smooth curve, and
  `internal/edge` finds the edge across it (the strongest brightness step of the edge's
  polarity within 5 px, kept only where it continues its neighbours, so a tile joint or
  a parallel kerb nearby doesn't capture it; sub-pixel), a point every 8 px; dragging a
  click re-snaps; where no edge is found the clicks are the line. On the synthetic
  backyard, 3 clicks 2 px off per line snap within 0.6 px of the true edges and find a
  mild lens as exactly as 15 careful clicks (K1 −0.213 for −0.215); a strong lens takes
  5 clicks per line (−0.648 for −0.645). The lens fit leaves out points far off their
  straightened line (a snap onto the wrong edge) and fits again; calibrate reports them. **Preview** draws the result with
  the same code as calibrate's image (grid, poles, straightened lines, the report) and
  gives the YAML to paste under `cameras.<cam>`. In the container:
  `docker exec goculus goculus calibrate -serve :8099 -config /config/config.yaml -cam
  backyard=rtsp://127.0.0.1:8554/backyard` (host network: the page is on the Pi's
  address). It runs only while the command runs.
- **`goculus calibrate -config … -cam name=url`** grabs a frame at the camera's own size
  and draws:
  - an image grid (0.1 steps, labelled) to read the marks' image positions;
  - once `ground:` is set, the **projected 1 m ground grid** (it must lie on the ground's
    own lines: tile joints, kerbs, edges), each mark with how far off it lands in cm,
    the zones, and each point with its radius as seen in perspective, all bent by the
    lens like the camera sees them;
  - the lens's lines as clicked and as fitted, things of known height with what they
    measure back, and 1.7 m poles on the marks.

  It prints the fit error (rms) and each mark's error, and names a mark that is off by
  much more than the others. On a synthetic tiled lawn with one mark measured 10 cm
  wrong, the fit error was 3.5 cm and the bad mark was named.
- **Limits:**
  - The ground must be one plane: steps, slopes or a raised bed bend it. Split those
    into separate cameras/areas, or keep the marks on the plane where people walk.
  - Without `lens`, wide-angle lenses bend straight lines; a homography can't, so errors
    grow towards the image edges. The lens model is radial only (no tangential
    distortion, centre at the image centre): fine for fixed security cameras.
  - Outside the marks' span the ground calibration extrapolates (on the synthetic yard a
    metre in front of the nearest mark: 15–20 cm off): put marks near the corners of the
    area that matters.
  - The foot point is the bottom of the box: good for people and pets, estimated
    (`occluded`) when the feet are hidden. Expect 10–30 cm near the camera, more far
    away.

### Motion: moving, stationary, arrived

From the tracker's Kalman velocity at the foot point:

- **speed** in m/s (with ground) or box heights per second (without);
- **stationary** after `still` (default 10 s) below `still_speed` (0.15 m/s, or 0.05
  h/s); **moving** again above `move_speed` (0.4 m/s, or 0.2 h/s). Hysteresis between the
  two keeps a person shifting on their feet from flapping;
- **arrived**: the object was seen moving at some point. A car standing still since
  goculus started has `arrived: false`; a car that drove in and parked has
  `arrived: true`.

### Zones

- A polygon in image coordinates (Frigate's copy over unchanged), optionally for some
  labels only.
- An object **enters** after `inertia` consecutive frames with its foot inside, and
  **leaves** after `leave` (default 3 s) outside, lost, or ended. Dwell time is kept.
- **Stationary in a zone:** after an object has been stationary inside for
  `stationary` (e.g. 30 s for parking), `zone.stationary` fires once for it, with
  `arrived`.
- **Occupancy** per zone and label, retained.
- `ignore` polygons per camera drop detections whose foot falls inside (a poster, a TV, a
  reflection); `min_score` per label.

### Points

A point is a named spot (a light, a gate, a door) with a `radius`: placed on the ground
in metres (`ground: [x, y]`, measured, needs calibration) or on the image (`at: [x, y]`),
radius in metres with calibration, else image heights:

- each frame, for each person (or the point's labels) it computes the distance from the
  point to the object's **current** position and to its **predicted** position `lead`
  ahead (position + velocity × lead; walking at 1.4 m/s with lead 1 s looks 1.4 m ahead);
- `level` = smooth falloff of the nearer of the two (1 at the point, 0 at the radius),
  the highest over all objects (N people light N lamps);
- `hold`: when the level drops, it is held for `hold` before following, so a lamp stays
  on while someone stops, turns, or is hidden for a moment, and doesn't flicker at the
  edge of the radius;
- `eta`: seconds until the nearest approaching object reaches the point at its current
  speed (0 if there), for the fade time;
- published when the level changes by `step` (0.1), or reaches 0 or 1 (a light left at
  0.91 when it should be full would stay so), at most at the frame rate.

**Areas.** A light that lights a stretch (a path, a pool's side) rather than a spot gets
an `area` (a ground polygon, metres) instead of `ground` and `radius`: level 1 anywhere
inside it, falling to 0 over `fade` metres (1.5) outside; the ETA is to its edge. A circle
fits a stretch badly: on the synthetic backyard, someone walking along the far side of
the pool lit circles at the pool's centreline to 0.3. Neighbouring areas overlap through
their fades, so at a border both lights are partly on.

**`moved: true`:** only objects seen moving count (`arrived`). A thing the detector takes
for a person and that never moves (a coat on a chair, a statue) lights nothing; someone
who walked in and sat down keeps their light. Limit: when a person walks right past the
phantom (20 cm), their tracks can swap and the phantom inherits the movement (1 run in
10 on the synthetic backyard; never at 0.6 m). Exclude a repeat phantom with `ignore`.

On the synthetic backyard with four area lights (`examples/synth/backyard.yaml`,
`TestBackyardLights`): each light reaches half its level 0.6–2.4 s before a walker gets
to its stretch; walking along the pool's far side lights it fully; standing at the end
keeps it full and steady; everything is off 8 s (the hold) and a moment after the walker
goes in; a still "person" by the pool lights nothing; a light comes up 0.6 s after
someone appears (two frames to confirm, three to see them move), before the camera's and
Zigbee's delays. The plan for the real backyard's lights is in the services repo
(`goculus/backyard-lights.md`).

## People: heights, posture, children

The guard use case (below) needs to tell a toddler from an adult, and a toddler walking
from one crawling. Two sources, both optional:

- **Heights** (`internal/geom/metrology.go`), from a calibrated camera with **vertical
  references**: two or more vertical edges of known height standing on the ground (wall
  corners, posts, door frames), as image bottom and top. Single-view metrology (Criminisi
  et al.): the horizon comes from the ground homography, the vertical vanishing point
  from the references, the scale from their heights. A person's height is measured up
  the true vertical from their feet to the box's top row: a box's top-centre is straight
  above its bottom-centre, while a person near the edge of a wide view leans with the
  converging verticals (15–18 cm off at the edges of the synthetic backyard; 5 cm with
  the vertical). Within ~3 m of the camera's foot, looking steeply down, boxes read
  ~20 cm tall (the box's bottom is the nearest toes, its top the back of the head);
  child decisions there lean on the pose. `calibrate` draws the references with what
  they measure back and a 1.7 m pole on every ground mark.
- **Pose** (optional, `detector.pose`: a YOLOv8 pose HEF, e.g. `yolov8s_pose_h8.hef`):
  the 17 COCO keypoints of every person, merged into the detector's person boxes by IoU.
  It runs only on frames with people.

**Heights do most of the work; pose is an addition.** Without keypoints (no pose model,
or it missed someone) a narrow box (width/height under 0.5) is someone standing and gives
its height; a wider one gives nothing. On the synthetic backyard both modes give every
person the same class once they've been measured standing; pose adds:

- a fast decision for people whose box can't be measured yet: dad walking in at the
  image's bottom edge (his box cut by the frame) stayed undecided for ~3 s without
  pose, so counted as a child: a false critical at the pool; with pose, a notice;
- children with no standing height: a crawling toddler is a child with pose, undecided
  without (guards warn all the same: undecided counts as a child);
- the posture (standing, crouching, sitting, lying).

Proportions alone are weak: on real photos without a height, 3 of 6 people right (a man
walking away in a long jacket read as a child, a 10-year-old as an adult). The cost of
pose on the Hailo, three cameras of people: 92 → 129 ms per batch, +7 % CPU, +56 MB.
Without height calibration there are only proportions: calibrate the verticals.

`internal/person` reads, per frame, a **posture** (standing, crouching, sitting, lying:
torso angle, knee angles, legs against torso, box shape; doubtful frames are unknown) and
**evidence** of child or adult, accumulated per track as log-odds:

| cue | when | child | adult |
|---|---|---|---|
| height | standing | < 1.3 m | > 1.5 m |
| legs / torso | standing | ~1.1 (toddler), ~1.4 | ≥ 1.55 |
| head / shoulders width | both ears seen | ~0.65 (toddler), ~0.53 | ~0.44 |
| crawling | never measured standing | weak | |

Once a track has stood for a while, its standing height is a ceiling: people don't
shrink, so a much shorter "standing" frame is a crouch seen from the front and gives no
evidence (without this, an adult kneeling at the pool read as a child standing). The
class is decided after 5 frames with evidence, at 0.7 / 0.3; `child` is the probability.

**Continuation.** When a person's track breaks (someone stands up and walks off in one
frame, the detector misses them), the new track that starts within 1.5 m (or one box
height, uncalibrated) of a person lost or ended in the last 5 s continues them: it takes
their evidence and their guard alerts, and says `continues: <old id>`.

## Guards: approaching a zone

A zone with a `guard` raises **`zone.approach`** events as people near it, with a
severity from how near they are and how fast they're coming:

```yaml
zones:
  pool:
    ground: [[0.6,4.6],[4.6,4.6],[4.6,12.8],[0.6,12.8]]   # metres (needs calibration)
    labels: [person]
    guard:
      who: child            # child (default: children, and the undecided) or any
      unknown_as_child: true
      notice:   {within: 3m,   eta: 5s}
      warning:  {within: 1.5m, eta: 2s}
      critical: {within: 0m,   eta: 1s}
      adult_nearby: 2m      # an adult this close lowers critical to warning
      hold: 10s
      lead: 1s
```

- A level is reached **within** a distance of the zone's edge (0: inside), or by **ETA**:
  moving towards it fast enough to reach it in that time (the foot is projected `lead`
  ahead). A child running at the pool is warned while still metres away.
- Levels rise at once and fall after `hold`, so a child stepping back for a moment
  doesn't silence the alarm. A person classified adult clears at once.
- A tracked **adult nearby** lowers critical to warning (someone is there), with 0.5 m of
  hysteresis. Adults the detector missed for a moment still count.
- **Lost** people keep their level for what's left of the hold (`lost: true`): a child
  who vanished at the edge isn't silently cleared.
- `goculus/<cam>/guards/<zone>` (retained) is the zone's level: its most severe person,
  `{zone, level, id, distance, eta, child, lost}`, `level: none` when calm.

On the synthetic backyard: the toddler walking to the pool reaches critical at 0.5 m by
ETA, a second before stepping onto the cover; with dad next to them it's a warning; the
running child is critical 1.4 m out; the crawler is a warning as a child; mum crouching
at the pool and dad never raise more than a notice (while undecided, for a frame or two).

**Safety.** This is an aid, not a safety device: cameras miss, detectors miss small
children, pools have blind spots, and a network or power cut ends it silently. Node‑RED
should alarm on `goculus/<cam>/status` not detecting and on `goculus/status` offline,
and nothing replaces supervision and a pool fence.

### Events and state

One event model, fanned out to every transport (MQTT, WebSocket, logs):

| event | when | main fields |
|---|---|---|
| `object.start` | a track is confirmed | id, label, score, x, y, (gx, gy) |
| `object.stationary` | an object stopped (see Motion) | id, label, arrived, x, y |
| `object.moving` | it moves again | id, label, speed |
| `object.end` | a track ends | id, label, duration, zones visited, arrived, reason (`no_frames`: the camera stopped sending frames) |
| `zone.enter` | an object enters a zone | zone, id, label, x, y |
| `zone.leave` | it leaves | zone, id, label, dwell |
| `zone.stationary` | an object stood still in the zone for `stationary` | zone, id, label, arrived, still_for |
| `zone.approach` | a person's alert level for a guarded zone changes | zone, id, level, distance, eta, adult_nearby, lost, child, class, posture, height |
| `camera.status` | recording/detection state changes | recording, detecting, detail |

Every event has `cam`, `type`, `ts` (the frame time, usable in `/api/clip`) and
`occluded` when the position is estimated. Events of a camera that stopped sending
frames (see Frames, Blind cameras) have `reason: no_frames` and the time they were
decided. People's events carry `continues`, `child`, `class`, `posture` and `height`
when known.

State, always current:

- per camera, **objects**: `[{id, label, score, x, y, gx, gy, vx, vy, speed, state,
  arrived, zones, occluded, since}]`, every frame while anything is in view;
- per zone, **occupancy**: `{person: n, car: n, …}`;
- per point, **level**: `{level, eta, id}`;
- per guarded zone, **guard**: `{zone, level, id, distance, eta, child, lost}`.

### MQTT

`goculus run` publishes (`internal/mqtt`, paho). Payloads are JSON; names in topics have
spaces as underscores (`teddy_bear`). It only publishes while connected (nothing queues
while the broker is away) and republishes every retained state on each (re)connection.
`<prefix>/status` is `online` on connect, `offline` on a clean stop and, through the
broker's last will, on a crash. QoS 1 for events and retained states, 0 for the
per-frame streams.

| topic | retained | payload |
|---|---|---|
| `goculus/status` | yes (LWT) | `online` / `offline` |
| `goculus/<cam>/events` | no | the events above |
| `goculus/<cam>/objects` | no | objects in view, each frame while not empty, then `[]` once |
| `goculus/<cam>/labels/<label>` | no | the objects of one label, each frame while any is in view, then `[]` once: `[{id, x, y, ground: {x, y}, speed, state, …}]` ("where are the cats", in metres with calibration) |
| `goculus/<cam>/zones/<zone>` | yes | occupancy |
| `goculus/<cam>/points/<point>` | yes | `{level, eta, id}`, on change |
| `goculus/<cam>/guards/<zone>` | yes | `{zone, level, id, distance, eta, child, lost}`, on change |
| `goculus/<cam>/status` | yes | `{detecting, detail}`: detecting is false while the detector is down or no frames came for 10 s, when the camera's objects end too (see Frames); recording to come |

### HTTP and WebSocket

- `GET /api/state`, `GET /api/cameras/<cam>/snapshot.jpg?boxes=1` (latest detection
  frame), the clip and keep calls above, `GET /health`.
- `GET /ws`: the event stream, plus state on connect.
- A bearer token protects control calls and the WebSocket, as in gocalis
  (`security.auth_token`).
- `/`: a minimal page with cameras and their objects, zones drawn on the latest
  snapshot, recording status, a from/to form that downloads a clip, and kept clips.
  Plain embedded HTML and JS, no frontend build.

### Node‑RED

`node-red-contrib-goculus`: a config node (URL, token), an **events** node (filter by
camera, zone, label and event type) and a **clip** node (camera + time range in, file
out, ready for a Telegram node).

## Configuration

```yaml
go2rtc: rtsp://127.0.0.1:8554
mqtt: {url: tcp://127.0.0.1:1883, user: "", password: "", prefix: goculus}
http: {listen: ":5050"}
security: {auth_token: ""}

record:
  dir: /var/lib/goculus/rec
  retain: 12h
  segment: 10s

detector:
  type: hailo
  model: /models/yolo26m.hef
  pose: /models/yolov8s_pose_h8.hef   # optional: keypoints for people
  fps: 5
  decode: all            # or keyframes
  stall: 20s             # restart a camera's ffmpeg after this long without a frame
  labels: [person, cat, dog]

track:
  max_lost: 3s
  gate: 9.21             # Mahalanobis gate (chi², 2 dof); 0 = off
  occlusion: true        # anchor boxes covered from below on their top edge

cameras:
  front_door:
    detect: front_door           # go2rtc stream for detection (substream)
    record: front_door_hd        # go2rtc stream for recording (main stream)
    latency: 2s
    labels: [person, cat, dog, car]
    zones:
      porch:
        polygon: [[0.135,0.818],[0.159,1],[1,1],[1,0.699],[0.338,0.693]]
        labels: [person]
        inertia: 5
        leave: 5s
      street:                    # someone parks: zone.stationary, arrived: true
        polygon: [[0,0.48],[1,0.45],[1,0.78],[0,0.70]]
        labels: [car]
        stationary: 30s
    ignore: []

  backyard:
    detect: backyard
    record: backyard_hd
    labels: [person, cat, dog]
    ground:                      # image point → metres on the ground (4 or more)
      - {image: [0.08, 0.95], ground: [0, 0]}
      - {image: [0.93, 0.96], ground: [6, 0]}
      - {image: [0.78, 0.42], ground: [6, 9]}
      - {image: [0.21, 0.43], ground: [0, 9]}
    verticals:                   # for people's heights: vertical edges of known height
      - {bottom: [0.25, 0.43], top: [0.24, 0.29], height: 2.4m}
      - {bottom: [0.64, 0.38], top: [0.65, 0.27], height: 2.3m}
    motion: {still: 10s, still_speed: 0.15, move_speed: 0.4}   # m/s with ground
    zones:
      pool:                      # see Guards
        ground: [[0.6,4.6],[4.6,4.6],[4.6,12.8],[0.6,12.8]]
        labels: [person]
        guard: {notice: {within: 3m, eta: 5s}, warning: {within: 1.5m, eta: 2s},
                critical: {within: 0m, eta: 1s}, adult_nearby: 2m}
    points:                      # the four lights; level 0–1 follows people
      light_1: {at: [0.20, 0.80], radius: 3, lead: 1s, hold: 8s, labels: [person]}
      light_2: {at: [0.70, 0.80], radius: 3, lead: 1s, hold: 8s, labels: [person]}
      light_3: {at: [0.30, 0.50], radius: 3, lead: 1s, hold: 8s, labels: [person]}
      light_4: {at: [0.72, 0.50], radius: 3, lead: 1s, hold: 8s, labels: [person]}
```

`goculus check` validates the file (streams reachable, zones inside 0–1, model loads)
and exits.

## Deployment

Docker, built on the Raspberry Pi that runs it (`Dockerfile`):

```
docker buildx build --build-context rpi-keyring=/usr/share/keyrings \
  --build-arg HAILORT_VERSION=$(dpkg-query -W -f='${Version}' hailort) \
  --target goculus-hailo -t goculus:hailo .
```

- **Targets:** `goculus-hailo` (Hailo detector, arm64), `goculus` (no native detectors),
  `test` (`docker run` it to run both modules' tests, without `-race`).
- **go-hailort** comes from the Go module proxy, at the version in `go.mod`.
- **HailoRT** comes from Raspberry Pi's archive (`hailort=$HAILORT_VERSION`), trusted with
  the **host's keyring** (`rpi-keyring` context). The key published at
  archive.raspberrypi.com has a SHA-1 self-signature, which Debian trixie's apt rejects
  since February 2026; the host's `raspberrypi-archive-keyring` package carries a newer
  one.
- **Versions:** the container's libhailort must equal the host's `hailo_pci` driver.
  goculus checks at startup; after a host `apt upgrade` that moves HailoRT it keeps
  retrying the detector, logs the mismatch naming both versions, and reports the cameras
  as not detecting. Change `HAILORT_VERSION` and rebuild.
- **Runtime:** Debian trixie slim with ffmpeg and libhailort (about 570 MB, mostly
  ffmpeg's libraries), uid 1000, `HOME` and `HAILORT_LOGGER_PATH` in `/tmp` (HailoRT keeps
  a cache in `$HOME/.hailo` and writes `hailort.log`).
- **Compose:** host network (go2rtc's RTSP and the broker on 127.0.0.1), `/dev/hailo0`,
  the config and models read-only, the MQTT password as a secret
  (`mqtt.password_file: /run/secrets/mqtt_password`):

  ```yaml
  goculus:
    build:
      context: /path/to/goculus
      additional_contexts:
        rpi-keyring: /usr/share/keyrings
      target: goculus-hailo
      args: {HAILORT_VERSION: "4.23.0"}
    image: goculus:hailo
    restart: unless-stopped
    network_mode: host
    user: "1000:1000"
    devices: [/dev/hailo0:/dev/hailo0]
    volumes:
      - ./goculus/config.yaml:/config/config.yaml:ro
      - ./goculus/models:/models:ro
    secrets: [mqtt_password]
  ```

- **Only one process can open a Hailo device:** stop the container before `bench` or
  the device tests.
- Models are downloaded (Hailo Model Zoo, or Raspberry Pi's `hailo-models`), not shipped;
  `scripts/models.sh` is to come.
- Disk (with the recorder): recordings on a local SSD. At 3 cameras × 2–3 Mbps that's
  about 30–50 GB for 12 h, and roughly 45 TB written per year. Check the drive's TBW.
- Running on the author's Pi (2026‑12‑01): one camera at 5 fps with `yolo26m`, about
  12.5 % of one core for the container (goculus and its ffmpeg); restarts publish
  `offline` then `online`.

## Resource budget

Measured with the spike, Pi 5 + Hailo‑8, a 1280×720 H.264 20 fps stream as input,
detection at 5 fps. CPU is % of one core.

| run | ffmpeg decode (each) | goculus process | detector | frame → result |
|---|---|---|---|---|
| `yolov8s_h8`, 1 camera | 9.6 %, 80 MB | 3.2 %, 63 MB | 10 ms/frame | ~50 ms |
| `yolo26m`, 3 cameras, batch 3 | 11.7 %, 85 MB | 10.5 %, 115 MB | 62 ms/batch | ~110 ms |
| tracker | — | 0.035 ms/frame | — | — |

Substreams smaller than 720p decode cheaper. Still to measure: the recorder (expected
under 5 % of a core for 3 cameras, since it only copies) and clip encoding.

## Synthetic scenes

Cameras weren't there yet, and children can't be asked to run at a pool for a test.
`internal/sim` renders a camera scene from a YAML description (`examples/synth`): a
pinhole camera (with radial distortion), the ground as textured regions (tiles, lawn,
the pool cover), walls with openings, posts, and people as articulated figures with
adult, child and toddler proportions walking, running, crouching, sitting and crawling
along timed paths. For each frame it knows the truth (positions, heights, postures,
boxes, keypoints) and plays a **detector**: boxes and keypoints with YOLO-like noise,
misses and scores. It also writes the **installer's config**: ground marks and verticals
"measured" with tape and image-reading errors, zones and points.

`go run ./tools/synth -scene examples/synth/backyard.yaml -out /tmp/by` writes
`frame0.png` (for `calibrate`), `video.mp4`, `annotated.mp4` (what goculus concludes:
tracks by class with heights and postures, guarded zones by level, approach events),
`truth.jsonl`, `dets.jsonl` (for `trackreplay`) and `config.yaml`.
`examples/synth/backyard.yaml` is modelled on the real backyard: a toddler walks to the
pool alone and onto its cover, dad hurries over; a child runs at the pool and stops short;
a toddler crawls across the lawn towards it; mum kneels to clean its edge; a child stands
at the barbecue. `TestBackyard` plays it with three seeds and checks every story.

What it doesn't model: lighting, motion blur, clothing, occlusion by things other than
people, and a real detector's failures (a real one misses more small children). Real
cameras get calibrated and checked on real footage; the synthetic scene is for logic.

## Testing

- Unit tests: letterbox, decoders (in go-hailort), tracker scenarios (walk, gap,
  low-score rescue, confirmation, expiry, crossing, class gate, passing occluder, gate,
  occlusion from below, walking behind a car, anchoring that ends), Hungarian, geometry
  (polygons, homography fit, degenerate marks), scene (parking with and without
  `arrived`, re-parking, short stops, zone inertia and leave, ground position and speed,
  lights following one and two people with lead, ETA and hold, guards continuing broken
  tracks), heights (metrology against the synthetic camera, with tape errors and lens
  distortion; leaning people near the edges), people (adult, short adult, child,
  toddler walking and crawling; an adult crouching for 30 s stays adult; the same
  without keypoints, where the crawler stays undecided), config
  parsing; to come: clip range selection.
- **Lens** (internal/geom, internal/sim): fitted from clicked lines on mild, medium and
  strong synthetic lenses (positions within 7.5 cm worst, the floor the noisy marks
  allow); through config and scene, a strong lens's ground error goes from 18/51 cm to
  2/4 cm (typical/worst; the test fails without the lens lines); stray points (part of a
  line 6 px off) are left out of the fit. Snapping (internal/edge) on the synthetic
  picture: 3 rough clicks per line within 0.6 px of the edges, the lens within 1 %. The
  calibration page is
  driven in headless Chromium during development (clicks in every mode, prompts, undo,
  delete, zoom, preview); `calibrate`'s YAML round-trips through the config parser.
- **End to end on synthetic scenes:** `TestBackyard` (internal/sim) runs the backyard
  through the simulated detector, the tracker and the scene, configured from the
  installer's (noisy) config, with three seeds, with and without pose: toddler critical before the pool, never
  critical with dad beside them, running child warned by ETA more than a metre out,
  crawler warned as a child, mum cleaning the pool never above notice, child at the
  barbecue warned, six tracks for six people.
- Real-data check of the scene: on the 25-minute street recording, the cars parked at
  the start were `zone.stationary` without `arrived`; the one car that drove in and
  parked fired `zone.stationary … arrived` 30 s after stopping, and `object.moving` when
  it drove away 4 minutes later; passing cars never counted as parked.
- **Recorded fixtures:** `goculus` can dump every frame's detections as JSON lines;
  `tools/trackreplay` runs the tracker over them. Real sequences (a car passing parked
  ones, a person walking behind a car) become regression tests.
- `internal/source` runs against a fake ffmpeg (a shell script that prints a stream line
  and frames), covering size parsing, giving up without a size, ffmpeg's last error in
  the returned error (credentials redacted), and shutdown.
- Build tags: `hailo` builds the Hailo plugin (needs cgo and libhailort); `hailo_device`
  marks tests that open a device. CI (`.github/workflows/test.yml`) runs the default,
  pure-Go build with `-race`; the hailo build and device tests run on a machine with
  HailoRT.
- `go test -race` doesn't run on Raspberry Pi 5 kernels (47-bit address space;
  ThreadSanitizer needs 48), so the Dockerfile's `test` stage on the Pi runs without it;
  CI runs it.
- Lint: `.golangci.yml` (from the golang-lint skill); not run yet, so not in CI.

## Development

- goculus requires go-hailort by version (`go.mod`). To work on both at once, clone
  go-hailort next to goculus and add a (gitignored) `go.work`:

  ```
  go 1.26.0
  use (
      .
      ../go-hailort
  )
  ```

- `goculus run -config config.yaml` runs every camera of the config: frame sources,
  batches to the detector (reopened with backoff if it fails, while the sources keep
  running: `internal/pipeline`), a tracker and scene per camera, events logged and
  published to MQTT. SIGTERM stops it cleanly; ffmpeg children die with it even on a
  crash (`Pdeathsig`). `config.example.yaml` is the documented example (a test keeps it
  valid).
- `go build ./cmd/goculus` builds without native detectors (`goculus version` lists
  none). `go build -tags hailo ./cmd/goculus` adds the Hailo one (needs cgo and
  libhailort).
- `goculus bench -model … -cam name=rtsp://…` runs detection and tracking on live
  streams; with `-config` also the cameras' scenes, printing their events; `-dump`
  records detections; `go run ./tools/trackreplay -in … [-config …]` replays them
  (tracker and scenes).
- `goculus calibrate -config … -cam name=url` draws a camera's calibration, zones and
  points on a frame (see Calibration).
- Only one process can open a Hailo device. Stop a running goculus before `bench`.
- Logging is `log/slog` (`internal/source` takes a `*slog.Logger`); `bench` prints
  human-readable lines.

## Roadmap

1. Repo skeleton: ~~source, detect (interface, registry, letterbox), track, dump, hailo
   plugin on go-hailort, `bench` and `trackreplay`~~ (moved from the spike,
   2026‑12‑01); config and supervise to do.
2. ~~Settle tracker gating on recorded data~~ (gate + occlusion handling, 2026‑12‑01);
   ~~scene: zones, motion, points, ground calibration, events; config.yaml;
   `calibrate`~~ (2026‑12‑01); ~~`goculus run` with MQTT (events, objects, labels,
   zones, points, statuses)~~ (2026‑12‑01); the WebSocket comes with the HTTP API.
   ~~Move bench's batching loop into `internal/pipeline`~~ (shared by run and bench).
3. Recorder, clips, keep, watchdog.
4. HTTP API, web page, `check`. With `run --role` and `check` the CLI moves to Cobra
   (golang-cli skill), with a persistent `--config`.
   Metrics on the HTTP plane (Prometheus `/metrics`): detector duration, frame age,
   frames and dropped frames per camera, ffmpeg restarts per camera, segment age for
   the watchdog. pprof behind an environment variable.
5. ~~Docker images and compose example~~ (2026‑12‑01); models script.
6. Node‑RED nodes.
7. ~~People and guards: heights (vertical references), pose keypoints (YOLOv8 pose on the
   shared device), posture and child/adult per track, continuation, `zone.approach` and
   guard states; tracker for people (foot gate, slack, floor, far matching); synthetic
   scenes~~ (2026‑12‑01). Next: real cameras' calibration and footage; pose crops at
   full resolution for people far away (a 0.85 m toddler 10 m out is ~25 px tall in a
   640 input: keypoints get unreliable).

## Open questions

- Audio in recordings: keep it for every camera, or per camera?
- How long kept clips live (forever, or a separate retention).
- Pet class grouping (cat/dog) by default?
- ~~Licence~~: MIT (LICENSE). Models are not included; most YOLO models are AGPL‑3.0.
