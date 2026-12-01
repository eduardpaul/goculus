# goculus

A small NVR for a few cameras on a Raspberry Pi 5 with a Hailo accelerator, written in
Go.

- **Rolling recording** of every camera (default 12 h), stream copy, almost no CPU.
- **Clips on demand**: a small MP4 for chat apps or the original with audio; **keep**
  ranges out of the rolling buffer.
- **People and pets**: detection on the Hailo‑8 (YOLOv8/11/26), **tracking** with stable
  IDs (ByteTrack), **zones** with enter/leave and occupancy.
- **Events out**: MQTT, WebSocket, HTTP API, a minimal web page, Node‑RED nodes.

Cameras come through [go2rtc](https://github.com/AlexxIT/go2rtc). goculus is not a
Frigate replacement: no review timeline, no database, no face recognition. Your
automation decides what to do with the events.

Status: design. Detection, tracking and the Hailo path work as a spike. See
[docs/main.md](docs/main.md).

Sibling module: [go-hailort](https://github.com/eduardpaul/go-hailort), the Go binding
for HailoRT.

MIT licence (LICENSE).
