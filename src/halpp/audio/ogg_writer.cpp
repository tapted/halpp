#include "halpp/audio/ogg_writer.hpp"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <mutex>

#include "espbase/main_loop.hpp"
#include "espbase/pm_lock.hpp"
#include "halpp/audio/microphone.hpp"
#include "halpp/config.hpp"
#include "halpp/system/board_power.hpp"

#if __has_include("esp_gmf_pipeline.h") && __has_include("encoder/esp_audio_enc_default.h") && \
    __has_include("impl/ogg_muxer.h")
#define HALPP_HAS_GMF_OGG_WRITER 1
#include "encoder/esp_audio_enc_default.h"
#include "encoder/impl/esp_opus_enc.h"
#include "esp_gmf_audio_enc.h"
#include "esp_gmf_audio_muxer.h"
#include "esp_gmf_element.h"
#include "esp_gmf_pipeline.h"
#include "esp_gmf_pool.h"
#include "esp_gmf_port.h"
#include "esp_gmf_task.h"
#include "esp_muxer.h"
#include "impl/ogg_muxer.h"
#else
#define HALPP_HAS_GMF_OGG_WRITER 0
#endif

static constexpr char TAG[] = "halpp::OggWriter";

namespace halpp::audio {

#if !HALPP_HAS_GMF_OGG_WRITER

struct OggWriter::Session {};

OggWriter::~OggWriter() = default;
EspResult<> OggWriter::start_to_buffer(HeapBuffer<uint8_t>&, size_t, uint32_t, OggWriterConfig) {
  return ESP_ERR_NOT_SUPPORTED;
}
EspResult<> OggWriter::start_to_file(FILE*, OggWriterConfig) { return ESP_ERR_NOT_SUPPORTED; }
EspResult<> OggWriter::start(WriteCb, void*, OggWriterConfig) { return ESP_ERR_NOT_SUPPORTED; }
void OggWriter::request_stop() {}
EspResult<OggWriteStats> OggWriter::wait() { return ESP_ERR_INVALID_STATE; }
bool OggWriter::is_running() const { return false; }
bool OggWriter::stop_requested() const { return false; }
void OggWriter::on_main_loop_done(void*) {}

#else

namespace {

constexpr uint32_t kAudioRailSettleMs = 15;
constexpr size_t kInitialBufReserveBytes = 32 * 1024;

EspResult<> ensure_encoder_registered() {
  static bool registered = false;
  if (registered) return ESP_OK;

  if (esp_audio_err_t err = esp_audio_enc_register_default(); err != ESP_AUDIO_ERR_OK) {
    ESP_LOGE(TAG, "esp_audio_enc_register_default failed: %d", static_cast<int>(err));
    return ESP_FAIL;
  }
  if (esp_muxer_err_t err = ogg_muxer_register(); err != ESP_MUXER_ERR_OK) {
    ESP_LOGE(TAG, "ogg_muxer_register failed: %d", static_cast<int>(err));
    return ESP_FAIL;
  }
  registered = true;
  return ESP_OK;
}

esp_gmf_err_io_t noop_acquire(void*, esp_gmf_payload_t*, uint32_t, int) { return ESP_GMF_IO_OK; }
esp_gmf_err_io_t noop_release(void*, esp_gmf_payload_t*, int) { return ESP_GMF_IO_OK; }

}  // namespace

struct OggWriter::Session {
  enum class DestKind : uint8_t { Callback = 0, Buffer, File };

  OggWriter* owner = nullptr;
  Microphone* mic = nullptr;
  OggWriterConfig cfg{};
  uint32_t sample_rate = 24000;
  size_t max_pcm_bytes = 0;

  DestKind dest_kind = DestKind::Callback;
  WriteCb write_cb = nullptr;
  void* write_ctx = nullptr;
  HeapBuffer<uint8_t>* out_buf = nullptr;
  size_t max_buf_bytes = 0;
  uint32_t buf_alloc_caps = 0;
  FILE* out_file = nullptr;

  ScopedPmLock pm_cpu{PmLock::CpuFreqMax};
  ScopedPmLock pm_ls{PmLock::NoLightSleep};
  bool audio_powered = false;
  bool started_rx = false;

  esp_gmf_pool_handle_t pool = nullptr;
  esp_gmf_pipeline_handle_t pipe = nullptr;
  esp_gmf_task_handle_t task = nullptr;
  SemaphoreHandle_t done_sem = nullptr;

  std::mutex mtx;
  bool torn_down = false;
  bool ml_pending = false;
  std::atomic<bool> stop_requested{false};
  std::atomic<bool> failed{false};
  std::atomic<bool> notified{false};
  std::atomic<size_t> pcm_bytes_read{0};
  size_t ogg_bytes_written = 0;

  ~Session() {
    teardown_hw();
    if (done_sem) {
      vSemaphoreDelete(done_sem);
      done_sem = nullptr;
    }
  }

  void teardown_hw() {
    if (torn_down) return;
    torn_down = true;
    if (pipe) {
      esp_gmf_pipeline_stop(pipe);
      esp_gmf_pipeline_destroy(pipe);
      pipe = nullptr;
    }
    if (task) {
      esp_gmf_task_deinit(task);
      task = nullptr;
    }
    if (pool) {
      esp_gmf_pool_deinit(pool);
      pool = nullptr;
    }
    if (started_rx && mic) {
      mic->end_rx(/*powerdown=*/true).log_error(TAG, "mic end_rx");
      started_rx = false;
    }
    if (audio_powered) {
      halpp::BoardPower::set_audio_power(false);
      audio_powered = false;
    }
  }

  EspResult<OggWriteStats> build_result() {
    const size_t pcm = pcm_bytes_read.load(std::memory_order_acquire);
    if (failed.load(std::memory_order_acquire) || ogg_bytes_written == 0 || pcm == 0) {
      return ESP_FAIL;
    }
    if (dest_kind == DestKind::Buffer && out_buf && ogg_bytes_written > 0) {
      (void)out_buf->reallocate(ogg_bytes_written, buf_alloc_caps);
    }
    const uint64_t bytes_per_sec = static_cast<uint64_t>(sample_rate) * sizeof(int16_t);
    OggWriteStats stats{
        .duration_ms = static_cast<uint32_t>((static_cast<uint64_t>(pcm) * 1000ULL) /
                                             std::max<uint64_t>(bytes_per_sec, 1ULL)),
        .pcm_bytes = pcm,
        .ogg_bytes = ogg_bytes_written,
        .stopped_by_user = stop_requested.load(std::memory_order_acquire),
    };
    return stats;
  }

  static esp_gmf_err_io_t in_acquire(void* handle, esp_gmf_payload_t* load, uint32_t wanted_size,
                                     int /*wait_ticks*/) {
    auto* s = static_cast<Session*>(handle);
    if (!s || !s->mic || !load || !load->buf) return ESP_GMF_IO_FAIL;

    const size_t already = s->pcm_bytes_read.load(std::memory_order_relaxed);
    if (s->stop_requested.load(std::memory_order_acquire) ||
        (s->max_pcm_bytes > 0 && already >= s->max_pcm_bytes)) {
      load->valid_size = 0;
      load->is_done = true;
      return ESP_GMF_IO_OK;
    }

    const size_t target = (s->max_pcm_bytes > 0)
                              ? std::min<size_t>(wanted_size, s->max_pcm_bytes - already)
                              : wanted_size;
    size_t filled = 0;
    while (filled < target) {
      if (s->stop_requested.load(std::memory_order_acquire)) break;
      auto res = s->mic->read(load->buf + filled, target - filled, /*timeout_ms=*/60);
      if (!res) {
        ESP_LOGE(TAG, "Mic read error: %s", esp_err_to_name(res.error()));
        s->failed.store(true, std::memory_order_release);
        return ESP_GMF_IO_FAIL;
      }
      filled += *res;
    }

    s->pcm_bytes_read.store(already + filled, std::memory_order_release);

    // Emit an explicit empty EOS frame on early stop so esp_gmf_audio_muxer reliably flushes and
    // closes the final Ogg page.
    if (filled < target && s->stop_requested.load(std::memory_order_acquire)) {
      load->valid_size = 0;
      load->is_done = true;
      return ESP_GMF_IO_OK;
    }

    load->valid_size = static_cast<int>(filled);
    load->is_done = false;
    return ESP_GMF_IO_OK;
  }

  static esp_gmf_err_io_t out_release(void* handle, esp_gmf_payload_t* load, int /*wait_ticks*/) {
    auto* s = static_cast<Session*>(handle);
    if (!s || !load) return ESP_GMF_IO_FAIL;
    if (load->valid_size <= 0 || !load->buf) return ESP_GMF_IO_OK;

    const size_t chunk = static_cast<size_t>(load->valid_size);
    const auto bytes = std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(load->buf), chunk);

    bool ok = false;
    switch (s->dest_kind) {
      case DestKind::Callback:
        ok = s->write_cb && s->write_cb(bytes, s->write_ctx);
        break;
      case DestKind::File:
        ok = s->out_file && (std::fwrite(bytes.data(), 1, bytes.size(), s->out_file) == bytes.size());
        break;
      case DestKind::Buffer: {
        const size_t needed = s->ogg_bytes_written + chunk;
        if (!s->out_buf || (s->max_buf_bytes > 0 && needed > s->max_buf_bytes)) {
          ESP_LOGE(TAG, "Ogg buffer limit exceeded at %zu bytes", s->ogg_bytes_written);
          ok = false;
          break;
        }
        if (needed > s->out_buf->size()) {
          size_t new_cap = s->out_buf->empty() ? kInitialBufReserveBytes : s->out_buf->size();
          while (new_cap < needed) {
            new_cap = (s->max_buf_bytes > 0) ? std::min(new_cap * 2, s->max_buf_bytes) : new_cap * 2;
          }
          if (!s->out_buf->reallocate(new_cap, s->buf_alloc_caps)) {
            ESP_LOGE(TAG, "Ogg buffer realloc failed at %zu bytes", new_cap);
            ok = false;
            break;
          }
        }
        std::memcpy(s->out_buf->data() + s->ogg_bytes_written, bytes.data(), chunk);
        ok = true;
        break;
      }
    }

    if (!ok) {
      s->failed.store(true, std::memory_order_release);
      s->stop_requested.store(true, std::memory_order_release);
      return ESP_GMF_IO_FAIL;
    }
    s->ogg_bytes_written += chunk;
    return ESP_GMF_IO_OK;
  }

  static esp_gmf_err_t event_cb(esp_gmf_event_pkt_t* event, void* ctx) {
    if (!event || !ctx) return ESP_GMF_ERR_OK;
    auto* s = static_cast<Session*>(ctx);
    if (event->type == ESP_GMF_EVT_TYPE_CHANGE_STATE) {
      const auto st = static_cast<esp_gmf_event_state_t>(event->sub);
      if (st == ESP_GMF_EVENT_STATE_ERROR) {
        ESP_LOGE(TAG, "GMF record pipeline error");
        s->failed.store(true, std::memory_order_release);
      }
      if (st == ESP_GMF_EVENT_STATE_ERROR || st == ESP_GMF_EVENT_STATE_FINISHED ||
          st == ESP_GMF_EVENT_STATE_STOPPED) {
        if (!s->notified.exchange(true, std::memory_order_acq_rel)) {
          bool push_ml = false;
          {
            std::lock_guard lock(s->mtx);
            if (s->cfg.on_complete && s->owner) {
              s->ml_pending = true;
              push_ml = true;
            }
          }
          if (s->done_sem) xSemaphoreGive(s->done_sem);
          if (push_ml) {
            main_loop.push_func(&OggWriter::on_main_loop_done, s);
          }
        }
      }
    }
    return ESP_GMF_ERR_OK;
  }
};

OggWriter::~OggWriter() {
  if (!session_) return;
  Session* s = session_;
  request_stop();
  if (s->done_sem) {
    xSemaphoreTake(s->done_sem, portMAX_DELAY);
  }
  bool delete_now = false;
  {
    std::lock_guard lock(s->mtx);
    s->teardown_hw();
    s->owner = nullptr;
    session_ = nullptr;
    delete_now = !s->ml_pending;
  }
  if (delete_now) delete s;
}

void OggWriter::on_main_loop_done(void* arg) {
  auto* s = static_cast<Session*>(arg);
  if (!s) return;

  void (*cb)(EspResult<OggWriteStats>, void*) = nullptr;
  void* cb_ctx = nullptr;
  EspResult<OggWriteStats> result = ESP_FAIL;

  {
    std::lock_guard lock(s->mtx);
    s->ml_pending = false;
    if (s->owner) {
      s->teardown_hw();
      result = s->build_result();
      cb = s->cfg.on_complete;
      cb_ctx = s->cfg.ctx;
      s->owner->session_ = nullptr;
      s->owner = nullptr;
    }
  }
  delete s;

  if (cb) cb(result, cb_ctx);
}

EspResult<> OggWriter::start_to_buffer(HeapBuffer<uint8_t>& out_buf, size_t max_bytes,
                                       uint32_t alloc_caps, OggWriterConfig cfg) {
  if (session_) return ESP_ERR_INVALID_STATE;
  if (EspError err = ensure_encoder_registered()) return err;

  const size_t init_reserve =
      (max_bytes > 0) ? std::min(kInitialBufReserveBytes, max_bytes) : kInitialBufReserveBytes;
  if (!out_buf.allocate(init_reserve, alloc_caps)) {
    ESP_LOGE(TAG, "Failed to reserve %zu B for Ogg output buffer", init_reserve);
    return ESP_ERR_NO_MEM;
  }

  auto* s = new Session();
  s->dest_kind = Session::DestKind::Buffer;
  s->out_buf = &out_buf;
  s->max_buf_bytes = max_bytes;
  s->buf_alloc_caps = alloc_caps;
  session_ = s;

  // Delegate common pipeline startup; start() detects pre-populated `session_`.
  return start(nullptr, nullptr, cfg);
}

EspResult<> OggWriter::start_to_file(FILE* file, OggWriterConfig cfg) {
  if (!file) return ESP_ERR_INVALID_ARG;
  if (session_) return ESP_ERR_INVALID_STATE;
  if (EspError err = ensure_encoder_registered()) return err;

  auto* s = new Session();
  s->dest_kind = Session::DestKind::File;
  s->out_file = file;
  session_ = s;
  return start(nullptr, nullptr, cfg);
}

EspResult<> OggWriter::start(WriteCb write_cb, void* write_ctx, OggWriterConfig cfg) {
  Session* s = session_;
  if (!s) {
    if (!write_cb) return ESP_ERR_INVALID_ARG;
    if (EspError err = ensure_encoder_registered()) return err;
    s = new Session();
    s->dest_kind = Session::DestKind::Callback;
    s->write_cb = write_cb;
    s->write_ctx = write_ctx;
    session_ = s;
  }

  auto abort_start = [&](EspError err) -> EspResult<> {
    session_ = nullptr;
    delete s;
    return err;
  };

  s->owner = this;
  s->mic = &mic_;
  s->cfg = cfg;
  s->sample_rate = mic_.config().sample_rate;
  s->max_pcm_bytes = (cfg.max_duration_ms > 0)
                         ? static_cast<size_t>(
                               (static_cast<uint64_t>(s->sample_rate) * sizeof(int16_t) *
                                static_cast<uint64_t>(cfg.max_duration_ms)) /
                               1000ULL)
                         : 0;

  s->done_sem = xSemaphoreCreateBinary();
  if (!s->done_sem) return abort_start(ESP_ERR_NO_MEM);

  if (!mic_.is_running()) {
    if constexpr (halpp::config::Power::PIN_AUDIO_POWER != GPIO_NUM_NC) {
      halpp::BoardPower::set_audio_power(true);
      s->audio_powered = true;
      vTaskDelay(pdMS_TO_TICKS(kAudioRailSettleMs) + 1);
    }
    if (EspError err = mic_.start_rx()) {
      return abort_start(err.log(TAG, "Microphone start_rx failed"));
    }
    s->started_rx = true;
  }

  if (esp_gmf_pool_init(&s->pool) != ESP_GMF_ERR_OK) return abort_start(ESP_ERR_NO_MEM);

  esp_opus_enc_config_t opus_cfg = {
      .sample_rate = static_cast<int>(s->sample_rate),
      .channel = 1,
      .bits_per_sample = 16,
      .bitrate = cfg.bitrate_bps,
      .frame_duration = ESP_OPUS_ENC_FRAME_DURATION_20_MS,
      .application_mode = ESP_OPUS_ENC_APPLICATION_VOIP,
      .complexity = 1,
      .enable_fec = false,
      .enable_dtx = false,
      .enable_vbr = true,
  };
  esp_audio_enc_config_t enc_cfg = {
      .type = ESP_AUDIO_TYPE_OPUS,
      .cfg = &opus_cfg,
      .cfg_sz = sizeof(opus_cfg),
  };
  esp_gmf_element_handle_t enc_proto = nullptr;
  if (esp_gmf_audio_enc_init(&enc_cfg, &enc_proto) != ESP_GMF_ERR_OK ||
      esp_gmf_pool_register_element(s->pool, enc_proto, nullptr) != ESP_GMF_ERR_OK) {
    ESP_LOGE(TAG, "Failed to register GMF aud_enc");
    return abort_start(ESP_FAIL);
  }

  esp_gmf_audio_muxer_cfg_t mux_cfg = {
      .muxer_type = ESP_MUXER_TYPE_OGG,
      .codec = ESP_MUXER_ADEC_OPUS,
      .output_type = ESP_GMF_AUDIO_MUXER_OUTPUT_STREAMING,
      .slice_duration = 0,
      .url_pattern = nullptr,
      .url_ctx = nullptr,
      .get_codec_spec_info_cb = nullptr,
      .get_codec_spec_info_ctx = nullptr,
  };
  esp_gmf_element_handle_t mux_proto = nullptr;
  if (esp_gmf_audio_muxer_init(&mux_cfg, &mux_proto) != ESP_GMF_ERR_OK ||
      esp_gmf_pool_register_element(s->pool, mux_proto, nullptr) != ESP_GMF_ERR_OK) {
    ESP_LOGE(TAG, "Failed to register GMF aud_muxer");
    return abort_start(ESP_FAIL);
  }

  const char* elements[] = {"aud_enc", "aud_muxer"};
  if (esp_gmf_pool_new_pipeline(s->pool, nullptr, elements, 2, nullptr, &s->pipe) !=
      ESP_GMF_ERR_OK) {
    ESP_LOGE(TAG, "Failed to create GMF record pipeline");
    return abort_start(ESP_FAIL);
  }

  esp_gmf_element_handle_t head_el = nullptr;
  esp_gmf_element_handle_t tail_el = nullptr;
  esp_gmf_pipeline_get_el_by_name(s->pipe, "aud_enc", &head_el);
  esp_gmf_pipeline_get_el_by_name(s->pipe, "aud_muxer", &tail_el);
  if (!head_el || !tail_el) return abort_start(ESP_FAIL);

  auto* in_port = static_cast<esp_gmf_port_handle_t>(NEW_ESP_GMF_PORT_IN_BYTE(
      reinterpret_cast<void*>(&Session::in_acquire), reinterpret_cast<void*>(&noop_release),
      nullptr, s, 960, ESP_GMF_MAX_DELAY));
  auto* out_port = static_cast<esp_gmf_port_handle_t>(NEW_ESP_GMF_PORT_OUT_BYTE(
      reinterpret_cast<void*>(&noop_acquire), reinterpret_cast<void*>(&Session::out_release),
      nullptr, s, 1024, ESP_GMF_MAX_DELAY));
  if (!in_port || !out_port ||
      esp_gmf_element_register_in_port(head_el, in_port) != ESP_GMF_ERR_OK ||
      esp_gmf_element_register_out_port(tail_el, out_port) != ESP_GMF_ERR_OK) {
    ESP_LOGE(TAG, "Failed to register GMF record ports");
    return abort_start(ESP_FAIL);
  }

  esp_gmf_task_cfg_t task_cfg = DEFAULT_ESP_GMF_TASK_CONFIG();
  task_cfg.thread.stack = cfg.task_stack_bytes;
  task_cfg.thread.prio = cfg.task_priority;
  task_cfg.thread.core = cfg.task_core;
  task_cfg.thread.stack_in_ext = false;
  task_cfg.name = "gmf_rec";
  if (esp_gmf_task_init(&task_cfg, &s->task) != ESP_GMF_ERR_OK ||
      esp_gmf_pipeline_bind_task(s->pipe, s->task) != ESP_GMF_ERR_OK ||
      esp_gmf_pipeline_set_event(s->pipe, &Session::event_cb, s) != ESP_GMF_ERR_OK ||
      esp_gmf_pipeline_loading_jobs(s->pipe) != ESP_GMF_ERR_OK) {
    ESP_LOGE(TAG, "Failed to initialize GMF record task/pipeline");
    return abort_start(ESP_FAIL);
  }

  esp_gmf_info_sound_t snd_info = {
      .format_id = ESP_AUDIO_TYPE_OPUS,
      .sample_rates = static_cast<int>(s->sample_rate),
      .bitrate = cfg.bitrate_bps,
      .channels = 1,
      .bits = 16,
  };
  esp_gmf_pipeline_report_info(s->pipe, ESP_GMF_INFO_SOUND, &snd_info, sizeof(snd_info));

  ESP_LOGI(TAG, "Recording Ogg Opus (%u Hz mono @ %d bps, max %lu ms)",
           static_cast<unsigned>(s->sample_rate), cfg.bitrate_bps,
           static_cast<unsigned long>(cfg.max_duration_ms));
  if (esp_gmf_pipeline_run(s->pipe) != ESP_GMF_ERR_OK) {
    ESP_LOGE(TAG, "esp_gmf_pipeline_run failed");
    return abort_start(ESP_FAIL);
  }

  return ESP_OK;
}

void OggWriter::request_stop() {
  if (session_) {
    session_->stop_requested.store(true, std::memory_order_release);
  }
}

EspResult<OggWriteStats> OggWriter::wait() {
  if (!session_) return ESP_ERR_INVALID_STATE;
  Session* s = session_;
  if (s->done_sem) {
    xSemaphoreTake(s->done_sem, portMAX_DELAY);
  }
  EspResult<OggWriteStats> result = ESP_FAIL;
  bool delete_now = false;
  {
    std::lock_guard lock(s->mtx);
    s->teardown_hw();
    result = s->build_result();
    s->owner = nullptr;
    session_ = nullptr;
    delete_now = !s->ml_pending;
  }
  if (delete_now) delete s;
  return result;
}

bool OggWriter::is_running() const { return session_ != nullptr; }

bool OggWriter::stop_requested() const {
  return session_ && session_->stop_requested.load(std::memory_order_acquire);
}

#endif  // HALPP_HAS_GMF_OGG_WRITER

}  // namespace halpp::audio
