# ESPHome USB video for VoIP Stack

An ESPHome component that sends video from a USB capture module (UVC, MJPEG) in
[ESPHome VoIP Stack](https://github.com/n-IA-hane/esphome-voip-stack) calls. Built for an ESP32-S3
with PSRAM and a composite-to-USB module (MacroSilicon MS2107).

Frames are passed on as the JPEGs the module makes. The module only runs while something needs it.

```yaml
external_components:
  - source: github://BlairC1/esphome-uvc-video@main
    components: [uvc_video]

usb_host:

uvc_video:
  id: entrance_video
  width: 640            # must be a mode the module offers at USB full speed
  height: 480
  framerate: 5
  stream_port: 8080     # optional: live MJPEG page, one viewer at a time, no password
  test_port: 8083       # optional: the same live page for a second viewer
  test_framerate: 15    # optional: run the module at this rate while that page is open, except in a call
  snapshot_port: 8081   # optional: one JPEG, waits up to 4 s for a real picture
  audio_port: 8082      # optional: a microphone as an endless WAV, one listener at a time, no password
  microphone: mic_main  # with audio_port: sound during a call, silence otherwise
  picture:              # optional: on while real pictures arrive, off for blank frames
    name: "Entrance Video"
  status:
    name: "Video Status"
  frame_rate:
    name: "Video Frame Rate"
  frame_size:
    name: "Video Frame Size"
  brightness:           # optional sliders: 0 is the module's own default
    name: "Video Brightness"
  contrast:
    name: "Video Contrast"
  saturation:
    name: "Video Saturation"

voip_stack:
  # ... your audio configuration ...
  video:
    codec: jpeg
    source: entrance_video
    width: 640
    height: 480
    framerate: 5
```

From a lambda:

- `id(entrance_video).start(60000)` runs the module for at least 60 s, so a picture is ready early
- `id(entrance_video).test(30000)` also logs the module's modes and picture controls
- `id(entrance_video).set_enabled(false)` stops it, for example during firmware updates
