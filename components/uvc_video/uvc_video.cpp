#include "uvc_video.h"

#ifdef USE_ESP32

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <esp_heap_caps.h>
#include <freertos/idf_additions.h>
#include <lwip/sockets.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>

namespace esphome {
namespace uvc_video {

static const char *const TAG = "uvc_video";

static constexpr uint32_t VIEWER_HOLD_MS = 3000;      // keep running this long after a test page
static constexpr uint32_t SNAPSHOT_WAIT_MS = 4000;    // how long a snapshot waits for a real picture

// ---------------------------------------------------------------------------
// Setup and sensors (main loop)
// ---------------------------------------------------------------------------
void UvcVideo::setup() {
  this->latest_lock_ = xSemaphoreCreateMutex();
  this->latest_ = static_cast<uint8_t *>(heap_caps_malloc(this->max_frame_, MALLOC_CAP_SPIRAM));
  if (this->latest_lock_ == nullptr || this->latest_ == nullptr) {
    this->status_ = "Out of memory";
    this->mark_failed();
    return;
  }

  uvc_host_driver_config_t drv{};
  drv.driver_task_stack_size = 5120;
  drv.driver_task_priority = 4;
  drv.xCoreID = 0;
  drv.create_background_task = true;
  drv.user_ctx = this;
  drv.event_cb = [](const uvc_host_driver_event_data_t *e, void *ctx) {
    auto *self = static_cast<UvcVideo *>(ctx);
    if (e->type == UVC_HOST_DRIVER_EVENT_DEVICE_CONNECTED) {
      self->usb_addr_ = e->device_connected.dev_addr;
      self->new_device_ = true;
    }
  };
  if (uvc_host_install(&drv) != ESP_OK) {
    this->status_ = "USB driver failed";
    this->mark_failed();
    return;
  }

  // Core 0, low priority: the audio processing is on core 1
  if (xTaskCreatePinnedToCoreWithCaps([](void *arg) { static_cast<UvcVideo *>(arg)->capture_(); }, "uvc_video", 6144,
                                      this, 2, nullptr, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
    this->status_ = "Out of memory";
    this->mark_failed();
    return;
  }

  if (this->stream_port_ != 0) {
    this->start_server_(this->stream_port_, [](httpd_req_t *req) -> esp_err_t {
      return static_cast<UvcVideo *>(req->user_ctx)->serve_stream_(req, false);
    });
  }
  if (this->test_port_ != 0) {
    this->start_server_(this->test_port_, [](httpd_req_t *req) -> esp_err_t {
      auto *self = static_cast<UvcVideo *>(req->user_ctx);
      self->testing_ = true;
      const esp_err_t err = self->serve_stream_(req, true);
      self->testing_ = false;
      return err;
    });
  }
  if (this->snapshot_port_ != 0) {
    this->start_server_(this->snapshot_port_, [](httpd_req_t *req) -> esp_err_t {
      return static_cast<UvcVideo *>(req->user_ctx)->serve_snapshot_(req);
    });
  }
#ifdef USE_UVC_VIDEO_AUDIO
  this->setup_audio_();
#endif
  if (this->picture_sensor_ != nullptr)
    this->picture_sensor_->publish_initial_state(false);
}

void UvcVideo::loop() {
  if (this->picture_sensor_ != nullptr && this->picture_sensor_->state != this->picture_)
    this->picture_sensor_->publish_state(this->picture_);

  const uint32_t now = millis();
  if (now - this->last_publish_ < 2000)
    return;
  const uint32_t frames = this->frames_;
  const float fps = (frames - this->published_frames_) * 1000.0f / (now - this->last_publish_);
  const float kb = frames != this->published_frames_ ? this->frame_bytes_ / 1000.0f : 0.0f;
  this->published_frames_ = frames;
  this->last_publish_ = now;
  if (this->frame_rate_sensor_ != nullptr && this->frame_rate_sensor_->state != fps)
    this->frame_rate_sensor_->publish_state(fps);
  if (this->frame_size_sensor_ != nullptr && this->frame_size_sensor_->state != kb)
    this->frame_size_sensor_->publish_state(kb);
  const char *status = this->status_;
  if (this->status_sensor_ != nullptr && status != this->published_status_) {
    this->published_status_ = status;
    this->status_sensor_->publish_state(status);
  }
}

void UvcVideo::dump_config() {
  ESP_LOGCONFIG(TAG,
                "USB video:\n"
                "  Mode: %ux%u MJPEG at %u fps\n"
                "  Stream port: %u\n"
                "  Test port: %u (%u fps)\n"
                "  Snapshot port: %u",
                this->width_, this->height_, this->fps_, this->stream_port_, this->test_port_,
                this->test_fps_, this->snapshot_port_);
#ifdef USE_UVC_VIDEO_AUDIO
  ESP_LOGCONFIG(TAG, "  Audio port: %u", this->audio_port_);
#endif
}

// ---------------------------------------------------------------------------
// When to run
// ---------------------------------------------------------------------------
void UvcVideo::want_for_(uint32_t duration_ms) {
  const uint32_t until = millis() + duration_ms;
  // Never shorten a longer request
  if (!this->want_ || static_cast<int32_t>(until - this->want_until_) > 0)
    this->want_until_ = until;
  this->want_ = true;
}

bool UvcVideo::wanted_() {
  if (!this->enabled_)
    return false;
  if (this->want_ && static_cast<int32_t>(this->want_until_ - millis()) <= 0)
    this->want_ = false;
  return this->want_ || this->call_active_;
}

// ---------------------------------------------------------------------------
// Frames (USB driver task)
// ---------------------------------------------------------------------------

/// Without a signal the module sends one flat colour. Its JPEG data is then the same few
/// bytes over and over (every 4 or 5 bytes, so also every 20), which no real picture is.
bool UvcVideo::is_flat_(const uint8_t *data, size_t size) {
  size_t p = 2;
  while (p + 4 <= size && data[p] == 0xFF) {
    const size_t length = (data[p + 2] << 8) | data[p + 3];
    const bool scan = data[p + 1] == 0xDA;
    p += 2 + length;
    if (scan)
      break;
  }
  if (p + 200 > size)
    return true;                                              // no picture data worth showing
  size_t compared = 0, different = 0;
  for (size_t i = p; i + 20 < size; i++) {
    compared++;
    different += data[i] != data[i + 20];
  }
  return different * 50 < compared;                           // under 2% differs
}

void UvcVideo::on_frame_(const uvc_host_frame_t *frame) {
  if (frame->data_len < 4 || frame->data_len > this->max_frame_)
    return;
  this->frame_bytes_ = frame->data_len;
  this->frames_++;

  // Two real pictures in a row, because the first one can be incomplete
  if (is_flat_(frame->data, frame->data_len)) {
    this->real_frames_ = 0;
    if (this->flat_frames_ < 2)
      this->flat_frames_++;
    if (this->flat_frames_ >= 2)
      this->picture_ = false;
  } else {
    this->flat_frames_ = 0;
    if (this->real_frames_ < 2)
      this->real_frames_++;
    if (this->real_frames_ >= 2)
      this->picture_ = true;
  }

  if (this->call_active_) {
    LockGuard lock(this->call_mutex_);
    const uint32_t timestamp = static_cast<uint32_t>(static_cast<uint64_t>(millis()) * 90U);
    if (this->call_callback_ != nullptr && this->call_cadence_.accept(timestamp)) {
      // VoIP Stack copies the frame during this call
      const voip_stack::EncodedVideoAccessUnit unit{frame->data, frame->data_len, timestamp, true};
      this->call_callback_(this->call_ctx_, unit);
    }
  }

  // Keep a copy for the test pages. If one is being read right now, skip this frame.
  if (xSemaphoreTake(this->latest_lock_, 0) == pdTRUE) {
    memcpy(this->latest_, frame->data, frame->data_len);
    this->latest_len_ = frame->data_len;
    this->latest_seq_++;
    xSemaphoreGive(this->latest_lock_);
  }
}

// ---------------------------------------------------------------------------
// VoIP Stack video source
// ---------------------------------------------------------------------------
voip_stack::VideoCapability UvcVideo::get_video_capability() const {
  voip_stack::VideoCapability capability;
  capability.payload_type = 26;
  capability.encoding = "JPEG";
  capability.width = this->width_;
  capability.height = this->height_;
  capability.max_fps = this->fps_;
  return capability;
}

bool UvcVideo::prepare_video(const voip_stack::VideoCapability &capability) {
  return !this->is_failed() && this->enabled_ && !this->call_active_ && capability.valid() && capability.is_jpeg() &&
         capability.width <= this->width_ && capability.height <= this->height_;
}

bool UvcVideo::start_video(voip_stack::EncodedVideoAccessUnitCallback callback, void *ctx,
                           const voip_stack::VideoCapability &capability) {
  if (callback == nullptr || !this->prepare_video(capability))
    return false;
  {
    LockGuard lock(this->call_mutex_);
    this->call_callback_ = callback;
    this->call_ctx_ = ctx;
    this->call_cadence_.reset(std::min(this->fps_, capability.max_fps));
  }
  this->call_active_ = true;
  ESP_LOGI(TAG, "Sending video in the call");
  return true;
}

void UvcVideo::stop_video() {
  // Once this returns no frame callback can still be using the call
  LockGuard lock(this->call_mutex_);
  this->call_active_ = false;
  this->call_callback_ = nullptr;
  this->call_ctx_ = nullptr;
}

// ---------------------------------------------------------------------------
// Capture task
// ---------------------------------------------------------------------------
void UvcVideo::capture_() {
  uint32_t last_seen = 0, last_change = 0;
  bool log_controls = true;
  while (true) {
    vTaskDelay(pdMS_TO_TICKS(50));

    if (this->describe_ && this->usb_addr_ == 0) {
      this->describe_ = false;
      ESP_LOGW(TAG, "No capture module found on the USB port");
    }
    if (this->new_device_ || this->describe_) {
      this->new_device_ = false;
      this->describe_ = false;
      log_controls = true;
      this->send_controls_ = true;
      if (this->stream_ == nullptr)
        this->status_ = "Ready";
      this->describe_module_();
    }

    const bool wanted = this->wanted_();
    // Also restart it if the frame rate should change: test page opened or closed, or a call began
    if (this->stream_ != nullptr && (!wanted || this->lost_ || this->open_fps_ != this->rate_())) {
      this->close_stream_();
      continue;
    }
    if (this->stream_ == nullptr) {
      if (!wanted || this->usb_addr_ == 0)
        continue;
      this->open_stream_();
      if (this->stream_ == nullptr) {
        vTaskDelay(pdMS_TO_TICKS(3000));
        continue;
      }
      last_seen = this->frames_;
      last_change = millis();
    }

    if (this->frames_ != last_seen) {
      last_seen = this->frames_;
      last_change = millis();
      this->status_ = "Streaming";
      // The module forgets its picture settings without power, so send them once frames arrive
      if (!this->lost_ && this->send_controls_.exchange(false)) {
        this->apply_controls_(log_controls);
        log_controls = false;
      }
    } else if (millis() - last_change > 3000) {
      this->status_ = "No frames";
      this->picture_ = false;
    }
  }
}

void UvcVideo::open_stream_() {
  const uint8_t fps = this->rate_();
  this->open_fps_ = fps;
  this->lost_ = false;
  this->real_frames_ = 0;
  this->flat_frames_ = 0;
  uvc_host_stream_config_t sc{};
  sc.usb.dev_addr = this->usb_addr_;
  sc.vs_format.h_res = this->width_;
  sc.vs_format.v_res = this->height_;
  sc.vs_format.fps = fps;
  sc.vs_format.format = UVC_VS_FORMAT_MJPEG;
  sc.advanced.number_of_frame_buffers = 2;
  sc.advanced.frame_size = this->max_frame_;
  sc.advanced.frame_heap_caps = MALLOC_CAP_SPIRAM;
  sc.advanced.number_of_urbs = 3;
  sc.advanced.urb_size = 10 * 512;                            // about 30 ms of slack in total
  sc.user_ctx = this;
  sc.event_cb = [](const uvc_host_stream_event_data_t *e, void *ctx) {
    if (e->type == UVC_HOST_DEVICE_DISCONNECTED)
      static_cast<UvcVideo *>(ctx)->lost_ = true;
  };
  sc.frame_cb = [](const uvc_host_frame_t *frame, void *ctx) -> bool {
    static_cast<UvcVideo *>(ctx)->on_frame_(frame);
    return true;
  };
  esp_err_t err = uvc_host_stream_open(&sc, pdMS_TO_TICKS(1000), &this->stream_);
  if (err == ESP_OK) {
    err = uvc_host_stream_start(this->stream_);
    if (err != ESP_OK)
      uvc_host_stream_close(this->stream_);
  }
  if (err != ESP_OK) {
    this->stream_ = nullptr;
    this->status_ = "Mode not accepted";
    ESP_LOGW(TAG, "%ux%u at %u fps failed: %s", this->width_, this->height_, fps, esp_err_to_name(err));
    return;
  }
  this->status_ = "Starting";
  this->send_controls_ = true;
  ESP_LOGI(TAG, "Capture started, %ux%u at %u fps (%u kB internal RAM free)", this->width_, this->height_, fps,
           static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));
}

void UvcVideo::close_stream_() {
  const bool gone = this->lost_;
  if (uvc_host_stream_close(this->stream_) != ESP_OK)
    return;                                                   // try again on the next pass
  this->stream_ = nullptr;
  this->lost_ = false;
  this->picture_ = false;
  if (gone && !this->new_device_)
    this->usb_addr_ = 0;
  this->status_ = gone ? "No capture module" : "Ready";
  ESP_LOGI(TAG, "%s", gone ? "Capture module disconnected" : "Capture stopped");
}

/// Log the module's modes, and its packet sizes: the ESP32-S3 needs one of 596 bytes or less.
void UvcVideo::describe_module_() {
  ESP_LOGI(TAG, "Capture module connected");
  static uvc_host_frame_info_t modes[24];
  size_t count = 24;
  if (uvc_host_get_frame_list(this->usb_addr_, 0, reinterpret_cast<uvc_host_frame_info_t(*)[]>(&modes), &count) ==
      ESP_OK) {
    for (size_t i = 0; i < count && i < 24; i++) {
      char rates[80] = "";
      size_t used = 0;
      for (int k = 0; k < modes[i].interval_type && k < CONFIG_UVC_INTERVAL_ARRAY_SIZE && used < 70; k++) {
        if (modes[i].interval[k] != 0)
          used += snprintf(rates + used, sizeof(rates) - used, " %.0f", 1e7f / modes[i].interval[k]);
      }
      ESP_LOGI(TAG, "  %s %ux%u fps:%s",
               modes[i].format == UVC_VS_FORMAT_MJPEG ? "MJPEG" : modes[i].format == UVC_VS_FORMAT_YUY2 ? "YUV" : "other",
               modes[i].h_res, modes[i].v_res, rates);
    }
  }
  usb_host_client_config_t cc{};
  cc.max_num_event_msg = 3;
  cc.async.client_event_callback = [](const usb_host_client_event_msg_t *, void *) {};
  usb_host_client_handle_t client;
  if (usb_host_client_register(&cc, &client) != ESP_OK)
    return;
  usb_device_handle_t dev;
  if (usb_host_device_open(client, this->usb_addr_, &dev) == ESP_OK) {
    const usb_config_desc_t *cfg;
    if (usb_host_get_active_config_descriptor(dev, &cfg) == ESP_OK) {
      const uint8_t *d = reinterpret_cast<const uint8_t *>(cfg);
      int iface = 0, alt = 0;
      for (size_t p = 0; p + 6 < cfg->wTotalLength && d[p] >= 2; p += d[p]) {
        if (d[p + 1] == 4) {                                  // interface
          iface = d[p + 2];
          alt = d[p + 3];
        } else if (d[p + 1] == 5 && (d[p + 2] & 0x80) && ((d[p + 3] & 3) == 1 || (d[p + 3] & 3) == 2)) {
          ESP_LOGI(TAG, "  interface %d.%d: %s, %d byte packets", iface, alt,
                   (d[p + 3] & 3) == 1 ? "isochronous" : "bulk", (d[p + 4] | d[p + 5] << 8) & 0x7FF);
        }
      }
    }
    usb_host_device_close(client, dev);
  }
  usb_host_client_handle_events(client, 0);
  usb_host_client_deregister(client);
}

/// Send the brightness, contrast and saturation settings (0 = the module's own default).
void UvcVideo::apply_controls_(bool log_all) {
  if (this->controls_stuck_ || this->usb_addr_ == 0)
    return;
  usb_host_client_config_t cc{};
  cc.max_num_event_msg = 3;
  cc.async.client_event_callback = [](const usb_host_client_event_msg_t *, void *) {};
  usb_host_client_handle_t client;
  if (usb_host_client_register(&cc, &client) != ESP_OK)
    return;
  usb_device_handle_t dev = nullptr;
  usb_transfer_t *x = nullptr;
  const usb_config_desc_t *cfg = nullptr;
  if (usb_host_device_open(client, this->usb_addr_, &dev) == ESP_OK &&
      usb_host_get_active_config_descriptor(dev, &cfg) == ESP_OK && usb_host_transfer_alloc(64, 0, &x) == ESP_OK) {
    // Find the module's picture processing unit
    const uint8_t *d = reinterpret_cast<const uint8_t *>(cfg);
    int iface = -1, vc = -1, unit = -1;
    uint32_t has = 0;
    for (size_t p = 0; p + 2 < cfg->wTotalLength && d[p] >= 2 && p + d[p] <= cfg->wTotalLength; p += d[p]) {
      if (d[p + 1] == 4 && d[p] >= 9) {
        iface = (d[p + 5] == 14 && d[p + 6] == 1) ? d[p + 2] : -1;      // video control
      } else if (iface >= 0 && d[p + 1] == 0x24 && d[p + 2] == 5 && d[p] >= 9 && unit < 0) {
        vc = iface;
        unit = d[p + 3];
        for (int i = 0; i < d[p + 7] && i < 3 && 8 + i < d[p]; i++)
          has |= static_cast<uint32_t>(d[p + 8 + i]) << (8 * i);
      }
    }
    static std::atomic<bool> done;
    x->device_handle = dev;
    x->bEndpointAddress = 0;
    x->callback = [](usb_transfer_t *) { done = true; };
    // One 2-byte control request: get (0x82 min, 0x83 max, 0x87 default) or set (0x01)
    auto request = [&](uint8_t req, uint8_t selector, int16_t &value) -> bool {
      if (this->controls_stuck_)
        return false;
      const bool get = req & 0x80;
      const uint8_t setup[10] = {static_cast<uint8_t>(get ? 0xA1 : 0x21), req, 0, selector,
                                 static_cast<uint8_t>(vc), static_cast<uint8_t>(unit), 2, 0,
                                 static_cast<uint8_t>(value & 0xFF), static_cast<uint8_t>((value >> 8) & 0xFF)};
      memcpy(x->data_buffer, setup, sizeof(setup));
      x->num_bytes = sizeof(setup);
      done = false;
      if (usb_host_transfer_submit_control(client, x) != ESP_OK)
        return false;
      const uint32_t start = millis();
      while (!done && millis() - start < 1500)
        usb_host_client_handle_events(client, pdMS_TO_TICKS(20));
      if (!done) {
        this->controls_stuck_ = true;                         // still in progress, so it can't be freed or reused
        ESP_LOGW(TAG, "The module stopped answering picture controls; restart to try again");
        return false;
      }
      if (x->status != USB_TRANSFER_STATUS_COMPLETED || (get && x->actual_num_bytes < 10))
        return false;
      if (get)
        value = static_cast<int16_t>(x->data_buffer[8] | x->data_buffer[9] << 8);
      return true;
    };
    if (unit < 0) {
      ESP_LOGW(TAG, "The module has no picture controls");
    } else {
      if (log_all)
        ESP_LOGI(TAG, "  picture controls: unit %d, supported 0x%05X", unit, static_cast<unsigned>(has));
      struct Control {
        const char *name;
        uint8_t selector, bit;
        bool is_signed;
      };
      static const Control CONTROLS[3] = {
          {"brightness", 0x02, 0, true}, {"contrast", 0x03, 1, false}, {"saturation", 0x07, 3, false}};
      for (int i = 0; i < 3; i++) {
        const Control &c = CONTROLS[i];
        if (!(has & (1u << c.bit))) {
          if (log_all)
            ESP_LOGI(TAG, "  %s: not supported", c.name);
          continue;
        }
        int16_t lo = 0, hi = 0, def = 0;
        if (!request(0x82, c.selector, lo) || !request(0x83, c.selector, hi) || !request(0x87, c.selector, def)) {
          ESP_LOGW(TAG, "  %s: can't read its range", c.name);
          continue;
        }
        const int l = c.is_signed ? lo : static_cast<uint16_t>(lo);
        const int h = c.is_signed ? hi : static_cast<uint16_t>(hi);
        const int m = c.is_signed ? def : static_cast<uint16_t>(def);
        const float offset = this->controls_[i] / 100.0f;
        const int want = m + static_cast<int>(lroundf(offset * (offset >= 0 ? h - m : m - l)));
        int16_t value = static_cast<int16_t>(want);
        const bool ok = request(0x01, c.selector, value);
        ESP_LOGI(TAG, "  %s: %s %d (range %d to %d, default %d)", c.name, ok ? "set to" : "refused", want, l, h, m);
      }
    }
  }
  if (this->controls_stuck_)
    return;
  if (x != nullptr)
    usb_host_transfer_free(x);
  if (dev != nullptr)
    usb_host_device_close(client, dev);
  usb_host_client_handle_events(client, 0);
  usb_host_client_deregister(client);
}

// ---------------------------------------------------------------------------
// Test pages
// ---------------------------------------------------------------------------

/// Wait for a frame newer than seq (up to 6 s) and copy it to dst.
size_t UvcVideo::next_frame_(uint32_t &seq, uint8_t *dst) {
  for (int i = 0; i < 600; i++) {
    if (!this->enabled_)
      return 0;
    this->want_for_(VIEWER_HOLD_MS);
    if (this->latest_seq_ != seq && xSemaphoreTake(this->latest_lock_, pdMS_TO_TICKS(20)) == pdTRUE) {
      const size_t n = this->latest_len_;
      memcpy(dst, this->latest_, n);
      seq = this->latest_seq_;
      xSemaphoreGive(this->latest_lock_);
      return n;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return 0;
}

/// Send in 4 kB pieces with short gaps, so a frame never holds up call audio.
static bool send_all(httpd_req_t *req, const char *p, size_t n) {
  while (n > 0) {
    const int sent = httpd_send(req, p, std::min<size_t>(n, 4096));
    if (sent <= 0)
      return false;
    p += sent;
    n -= sent;
    if (n > 0)
      vTaskDelay(pdMS_TO_TICKS(3));
  }
  return true;
}

static void low_priority(httpd_req_t *req) {
  const int tos = 0x20;                                       // Wi-Fi "background" class, below voice
  setsockopt(httpd_req_to_sockfd(req), IPPROTO_IP, IP_TOS, &tos, sizeof(tos));
}

esp_err_t UvcVideo::serve_stream_(httpd_req_t *req, bool test) {
  // Per viewer: two servers can be in here at once
  const std::unique_ptr<uint8_t, decltype(&heap_caps_free)> frame(
      static_cast<uint8_t *>(heap_caps_malloc(this->max_frame_, MALLOC_CAP_SPIRAM)), heap_caps_free);
  uint8_t *const buf = frame.get();
  if (buf == nullptr)
    return ESP_FAIL;
  low_priority(req);
  uint32_t seq = this->latest_seq_;
  size_t n = this->next_frame_(seq, buf);
  if (n == 0) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    httpd_resp_send(req, this->status_, HTTPD_RESP_USE_STRLEN);
    return ESP_FAIL;
  }
  static const char HEAD[] = "HTTP/1.0 200 OK\r\nConnection: close\r\nCache-Control: no-store\r\n"
                             "Content-Type: multipart/x-mixed-replace;boundary=frame\r\n\r\n--frame\r\n";
  if (!send_all(req, HEAD, sizeof(HEAD) - 1))
    return ESP_FAIL;
  while (n > 0) {
    const uint32_t started = millis();
    char part[80];
    const int len = snprintf(part, sizeof(part), "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                             static_cast<unsigned>(n));
    if (!send_all(req, part, len) || !send_all(req, reinterpret_cast<const char *>(buf), n) ||
        !send_all(req, "\r\n--frame\r\n", 11))
      break;
    // While the test page runs the module faster, this viewer still gets the normal rate
    const uint32_t fast = this->open_fps_;
    if (!test && fast > this->fps_) {
      const uint32_t skip = 1000 / this->fps_ - 500 / fast, spent = millis() - started;
      if (spent < skip)
        vTaskDelay(pdMS_TO_TICKS(skip - spent));
      seq = this->latest_seq_;
    }
    n = this->next_frame_(seq, buf);
  }
  return ESP_FAIL;                                            // closes the connection
}

/// One picture. Waits a few seconds for a real one, then sends whatever the module gives.
esp_err_t UvcVideo::serve_snapshot_(httpd_req_t *req) {
  static uint8_t *buf = static_cast<uint8_t *>(heap_caps_malloc(this->max_frame_, MALLOC_CAP_SPIRAM));
  if (buf == nullptr)
    return ESP_FAIL;
  low_priority(req);
  const uint32_t start = millis();
  uint32_t seq = this->latest_seq_;
  size_t n;
  do {
    n = this->next_frame_(seq, buf);
  } while (n > 0 && !this->picture_ && millis() - start < SNAPSHOT_WAIT_MS);
  if (n == 0) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_send(req, this->status_, HTTPD_RESP_USE_STRLEN);
  }
  char head[128];
  const int len = snprintf(head, sizeof(head),
                           "HTTP/1.0 200 OK\r\nConnection: close\r\nCache-Control: no-store\r\n"
                           "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                           static_cast<unsigned>(n));
  if (send_all(req, head, len))
    send_all(req, reinterpret_cast<const char *>(buf), n);
  return ESP_FAIL;
}

#ifdef USE_UVC_VIDEO_AUDIO
// ---------------------------------------------------------------------------
// Audio page: the microphone as a WAV that never ends, for recorders
// ---------------------------------------------------------------------------
static constexpr size_t AUDIO_BUFFER = 32768;                 // 1 s at 16 kHz
static constexpr int64_t AUDIO_LATE_MS = 200;                 // no sound for this long: send silence instead

void UvcVideo::setup_audio_() {
  this->audio_ = xStreamBufferCreateWithCaps(AUDIO_BUFFER, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (this->audio_ == nullptr) {
    ESP_LOGE(TAG, "No memory for the audio page");
    return;
  }
  // Runs on the microphone's task: never waits, and only copies while someone listens.
  // It doesn't start the microphone, so there is only sound during a call.
  this->microphone_->add_data_callback([this](const microphone::AudioCapture &capture) {
    if (this->audio_wanted_ && xStreamBufferSpacesAvailable(this->audio_) >= capture.data.size())
      xStreamBufferSend(this->audio_, capture.data.data(), capture.data.size(), 0);
  });
  this->start_server_(this->audio_port_, [](httpd_req_t *req) -> esp_err_t {
    return static_cast<UvcVideo *>(req->user_ctx)->serve_audio_(req);
  });
}

/// Keeps to real time: sound while the microphone runs, silence while it doesn't, so a
/// recorder that also takes the video always gets both and they stay together.
esp_err_t UvcVideo::serve_audio_(httpd_req_t *req) {
  low_priority(req);
  const audio::AudioStreamInfo info = this->microphone_->get_audio_stream_info();
  const uint32_t rate = info.get_sample_rate();
  const uint16_t channels = info.get_channels(), bits = info.get_bits_per_sample();
  const uint16_t frame = channels * bits / 8;
  const uint32_t rate_bytes = rate * frame;
  if (rate == 0 || frame == 0)
    return ESP_FAIL;

  char head[256];
  int n = snprintf(head, sizeof(head),
                   "HTTP/1.0 200 OK\r\nConnection: close\r\nCache-Control: no-store\r\n"
                   "Content-Type: audio/wav\r\n\r\n");
  const auto put = [&](const void *data, size_t size) {
    memcpy(head + n, data, size);                             // WAV and the ESP32 are both little-endian
    n += size;
  };
  const uint32_t endless = 0x7FFFFFFF, format_size = 16;
  const uint16_t pcm = 1;
  put("RIFF", 4), put(&endless, 4), put("WAVEfmt ", 8), put(&format_size, 4), put(&pcm, 2), put(&channels, 2);
  put(&rate, 4), put(&rate_bytes, 4), put(&frame, 2), put(&bits, 2), put("data", 4), put(&endless, 4);
  if (!send_all(req, head, n))
    return ESP_FAIL;

  static uint8_t *buf = static_cast<uint8_t *>(heap_caps_malloc(4096, MALLOC_CAP_SPIRAM));
  if (buf == nullptr)
    return ESP_FAIL;
  xStreamBufferReset(this->audio_);
  this->audio_wanted_ = true;
  const uint32_t start = millis();
  uint64_t sent = 0;                                          // bytes
  while (this->enabled_) {
    vTaskDelay(pdMS_TO_TICKS(40));
    const uint64_t due = static_cast<uint64_t>(millis() - start) * rate / 1000 * frame;
    // Everything the microphone has, even if that is a little early
    size_t got;
    bool ok = true;
    while (ok && (got = xStreamBufferReceive(this->audio_, buf, 4096, 0)) > 0) {
      ok = send_all(req, reinterpret_cast<const char *>(buf), got);
      sent += got;
    }
    // More than 200 ms behind means that the microphone is off. Catch up to 100 ms behind.
    if (ok && sent + rate_bytes / 1000 * AUDIO_LATE_MS < due) {
      size_t silence = static_cast<size_t>(due - sent - rate_bytes / 10) / frame * frame;
      memset(buf, 0, 4096);
      while (ok && silence > 0) {
        const size_t part = std::min<size_t>(silence, 4096);
        ok = send_all(req, reinterpret_cast<const char *>(buf), part);
        sent += part;
        silence -= part;
      }
    }
    if (!ok)
      break;
  }
  this->audio_wanted_ = false;
  return ESP_FAIL;                                            // closes the connection
}
#endif

void UvcVideo::start_server_(uint16_t port, esp_err_t (*handler)(httpd_req_t *)) {
  httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
  hc.server_port = port;
  hc.ctrl_port = port;                                        // UDP, so it can share the number
  hc.max_open_sockets = 2;
  hc.backlog_conn = 2;
  hc.lru_purge_enable = true;
  hc.task_priority = 2;
  hc.core_id = 0;
  hc.stack_size = 6144;
  hc.task_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
  httpd_handle_t server = nullptr;
  httpd_uri_t uri{};
  uri.uri = "/";
  uri.method = HTTP_GET;
  uri.handler = handler;
  uri.user_ctx = this;
  if (httpd_start(&server, &hc) != ESP_OK || httpd_register_uri_handler(server, &uri) != ESP_OK)
    ESP_LOGE(TAG, "Web server on port %u failed to start", port);
}

// ---------------------------------------------------------------------------
// Picture control sliders
// ---------------------------------------------------------------------------
void UvcVideoNumber::setup() {
  float value = 0.0f;
  this->pref_ = this->make_entity_preference<float>();
  if (!this->pref_.load(&value) || !std::isfinite(value))
    value = 0.0f;
  this->parent_->set_control(this->index_, value);
  this->publish_state(value);
}

void UvcVideoNumber::control(float value) {
  this->parent_->set_control(this->index_, value);
  this->pref_.save(&value);
  this->publish_state(value);
}

}  // namespace uvc_video
}  // namespace esphome

#endif  // USE_ESP32
