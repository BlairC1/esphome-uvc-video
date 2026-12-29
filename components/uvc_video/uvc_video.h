#pragma once

#include "esphome/core/defines.h"

#ifdef USE_ESP32

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/number/number.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/voip_stack/video.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"

#ifdef USE_UVC_VIDEO_AUDIO
#include "esphome/components/microphone/microphone.h"
#endif

#include <esp_http_server.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/stream_buffer.h>
#include <usb/usb_host.h>
#include <usb/uvc_host.h>

#include <atomic>

#ifndef USE_ESPHOME_VOIP_STACK_VIDEO_JPEG
#error "uvc_video needs voip_stack: video: with codec: jpeg and source: set to its ID"
#endif

namespace esphome {
namespace uvc_video {

/// A USB video capture module (UVC, MJPEG) as a VoIP Stack video source.
///
/// The module only runs while something wants a picture: a call with video, a test page,
/// or start(). Frames are passed on as they are; nothing is decoded or re-encoded.
class UvcVideo : public Component, public voip_stack::EncodedVideoSource {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  void set_size(uint16_t width, uint16_t height) {
    this->width_ = width;
    this->height_ = height;
  }
  void set_framerate(uint8_t fps) { this->fps_ = fps; }
  void set_max_frame_size(size_t size) { this->max_frame_ = size; }
  void set_stream_port(uint16_t port) { this->stream_port_ = port; }
  /// The live stream again on another port. Opening it runs the module at this rate, except in a call.
  void set_test(uint16_t port, uint8_t fps) {
    this->test_port_ = port;
    this->test_fps_ = fps;
  }
  void set_snapshot_port(uint16_t port) { this->snapshot_port_ = port; }
#ifdef USE_UVC_VIDEO_AUDIO
  void set_audio(microphone::Microphone *microphone, uint16_t port) {
    this->microphone_ = microphone;
    this->audio_port_ = port;
  }
#endif
  void set_picture_sensor(binary_sensor::BinarySensor *s) { this->picture_sensor_ = s; }
  void set_status_sensor(text_sensor::TextSensor *s) { this->status_sensor_ = s; }
  void set_frame_rate_sensor(sensor::Sensor *s) { this->frame_rate_sensor_ = s; }
  void set_frame_size_sensor(sensor::Sensor *s) { this->frame_size_sensor_ = s; }

  /// Run the module for at least this long, so a picture is ready when it's needed.
  void start(uint32_t duration_ms) { this->want_for_(duration_ms); }
  /// Same, and log the module's modes, packet sizes and picture controls.
  void test(uint32_t duration_ms) {
    this->describe_ = true;
    this->want_for_(duration_ms);
  }
  /// Stop everything and stay stopped (firmware updates), or allow it again.
  void set_enabled(bool enabled) { this->enabled_ = enabled; }
  /// True while real pictures arrive; false for the flat frames sent without a signal.
  bool has_picture() const { return this->picture_; }
  /// 0 brightness, 1 contrast, 2 saturation; -100 to 100, 0 is the module's default.
  void set_control(int index, float percent) {
    this->controls_[index] = percent;
    this->send_controls_ = true;
  }

  // voip_stack::EncodedVideoSource
  voip_stack::VideoCapability get_video_capability() const override;
  size_t max_encoded_access_unit_bytes() const override { return this->max_frame_; }
  bool prepare_video(const voip_stack::VideoCapability &capability) override;
  bool start_video(voip_stack::EncodedVideoAccessUnitCallback callback, void *ctx,
                   const voip_stack::VideoCapability &capability) override;
  void stop_video() override;

 protected:
  void want_for_(uint32_t duration_ms);
  bool wanted_();
  static bool is_flat_(const uint8_t *data, size_t size);
  void on_frame_(const uvc_host_frame_t *frame);
  void capture_();
  void open_stream_();
  void close_stream_();
  void describe_module_();
  void apply_controls_(bool log_all);
  size_t next_frame_(uint32_t &seq, uint8_t *dst);
  uint8_t rate_() const { return this->testing_ && !this->call_active_ ? this->test_fps_ : this->fps_; }
  esp_err_t serve_stream_(httpd_req_t *req, bool test);
  esp_err_t serve_snapshot_(httpd_req_t *req);
#ifdef USE_UVC_VIDEO_AUDIO
  void setup_audio_();
  esp_err_t serve_audio_(httpd_req_t *req);
#endif
  void start_server_(uint16_t port, esp_err_t (*handler)(httpd_req_t *));

  uint16_t width_{640};
  uint16_t height_{480};
  uint8_t fps_{5};
  uint8_t test_fps_{5};
  size_t max_frame_{102400};
  uint16_t stream_port_{0};
  uint16_t test_port_{0};
  uint16_t snapshot_port_{0};

  binary_sensor::BinarySensor *picture_sensor_{nullptr};
  text_sensor::TextSensor *status_sensor_{nullptr};
  sensor::Sensor *frame_rate_sensor_{nullptr};
  sensor::Sensor *frame_size_sensor_{nullptr};
  uint32_t last_publish_{0};
  uint32_t published_frames_{0};
  const char *published_status_{nullptr};

  // Shared between the main loop, the USB driver, the capture task and the web servers
  std::atomic<const char *> status_{"No capture module"};
  std::atomic<uint32_t> want_until_{0};
  std::atomic<bool> want_{false};
  std::atomic<bool> enabled_{true};
  std::atomic<bool> testing_{false};                          // someone has the test stream open
  std::atomic<uint8_t> open_fps_{0};                          // what the module was started at
  std::atomic<bool> describe_{false};
  std::atomic<bool> send_controls_{false};
  std::atomic<bool> new_device_{false};
  std::atomic<bool> lost_{false};
  std::atomic<uint8_t> usb_addr_{0};
  std::atomic<uint32_t> frames_{0};
  std::atomic<uint32_t> frame_bytes_{0};
  std::atomic<bool> picture_{false};
  std::atomic<float> controls_[3]{};

  // Newest frame, for the test pages
  SemaphoreHandle_t latest_lock_{nullptr};
  uint8_t *latest_{nullptr};
  size_t latest_len_{0};
  std::atomic<uint32_t> latest_seq_{0};

  // Capture task and USB driver only
  uvc_host_stream_hdl_t stream_{nullptr};
  bool controls_stuck_{false};
  uint8_t real_frames_{0};
  uint8_t flat_frames_{0};

#ifdef USE_UVC_VIDEO_AUDIO
  // Sound for the audio page: the microphone's task writes, the web server reads
  microphone::Microphone *microphone_{nullptr};
  uint16_t audio_port_{0};
  StreamBufferHandle_t audio_{nullptr};
  std::atomic<bool> audio_wanted_{false};
#endif

  // The call that is sending video
  Mutex call_mutex_;
  std::atomic<bool> call_active_{false};
  voip_stack::EncodedVideoAccessUnitCallback call_callback_{nullptr};
  void *call_ctx_{nullptr};
  voip_stack::RtpFrameCadence90k call_cadence_;
};

class UvcVideoNumber : public number::Number, public Component {
 public:
  void set_parent(UvcVideo *parent, int index) {
    this->parent_ = parent;
    this->index_ = index;
  }
  void setup() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

 protected:
  void control(float value) override;
  UvcVideo *parent_{nullptr};
  int index_{0};
  ESPPreferenceObject pref_;
};

}  // namespace uvc_video
}  // namespace esphome

#endif  // USE_ESP32
