#include "halpp/audio/ogg_reader.hpp"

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

#if __has_include("esp_gmf_pipeline.h") && __has_include("decoder/esp_audio_dec_default.h") && \
    __has_include("esp_gmf_rate_cvt.h")
#define HALPP_HAS_GMF_OGG_READER 1
#include "decoder/esp_audio_dec_default.h"
#include "esp_audio_simple_dec_default.h"
#include "esp_gmf_audio_dec.h"
#include "esp_gmf_element.h"
#include "esp_gmf_pipeline.h"
#include "esp_gmf_pool.h"
#include "esp_gmf_port.h"
#include "esp_gmf_rate_cvt.h"
#include "esp_gmf_task.h"
#else
#define HALPP_HAS_GMF_OGG_READER 0
#endif

static constexpr char TAG[] = "halpp::OggReader";

namespace halpp::audio {

#if !HALPP_HAS_GMF_OGG_READER

struct OggReader::Session {};

OggReader::~OggReader() = default;
EspResult<> OggReader::start_from_memory(std::span<const uint8_t>, OggReaderConfig) {
  return ESP_ERR_NOT_SUPPORTED;
}
EspResult<> OggReader::start_from_file(FILE*, OggReaderConfig) { return ESP_ERR_NOT_SUPPORTED; }
EspResult<> OggReader::start_from_path(const char*, OggReaderConfig) {
  return ESP_ERR_NOT_SUPPORTED;
}
EspResult<> OggReader::start(ReadCb, void*, OggReaderConfig) { return ESP_ERR_NOT_SUPPORTED; }
void OggReader::request_stop() {}
EspResult<OggReadStats> OggReader::wait() { return ESP_ERR_INVALID_STATE; }
bool OggReader::is_running() const { return false; }
bool OggReader::stop_requested() const { return false; }
void OggReader::on_main_loop_done(void*) {}

#else

namespace {

constexpr uint32_t kOpusDecodeRateHz = 48000;

EspResult<> ensure_decoder_registered() {
  static bool registered = false;
  if (registered) return ESP_OK;

  if (esp_audio_err_t err = esp_audio_dec_register_default(); err != ESP_AUDIO_ERR_OK) {
    ESP_LOGE(TAG, "esp_audio_dec_register_default failed: %d", static_cast<int>(err));
    return ESP_FAIL;
  }
  if (esp_audio_err_t err = esp_audio_simple_dec_register_default(); err != ESP_AUDIO_ERR_OK) {
    ESP_LOGE(TAG, "esp_audio_simple_dec_register_default failed: %d", static_cast<int>(err));
    return ESP_FAIL;
  }
  registered = true;
  return ESP_OK;
}

esp_gmf_err_io_t noop_acquire(void*, esp_gmf_payload_t*, uint32_t, int) { return ESP_GMF_IO_OK; }
esp_gmf_err_io_t noop_release(void*, esp_gmf_payload_t*, int) { return ESP_GMF_IO_OK; }

}  // namespace

struct OggReader::Session {
  enum class SrcKind : uint8_t { Callback = 0, Memory, File };

  OggReader* owner = nullptr;
  AudioSink* sink = nullptr;
  OggReaderConfig cfg{};

  SrcKind src_kind = SrcKind::Callback;
  ReadCb read_cb = nullptr;
  void* read_ctx = nullptr;
  const uint8_t* mem_data = nullptr;
  size_t mem_size = 0;
  size_t mem_offset = 0;
  FILE* file = nullptr;
  bool owns_file = false;

  ScopedPmLock pm_cpu{PmLock::CpuFreqMax};
  ScopedPmLock pm_ls{PmLock::NoLightSleep};
  bool sink_started = false;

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
  std::atomic<size_t> pcm_bytes_written{0};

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
    if (owns_file && file) {
      std::fclose(file);
      file = nullptr;
      owns_file = false;
    }
    if (sink_started && sink) {
      const bool cancelled = stop_requested.load(std::memory_order_acquire);
      const bool err = failed.load(std::memory_order_acquire);
      if (!cancelled && !err) {
        sink->drain(CancelToken{stop_requested});
      }
      sink->end();
      sink_started = false;
    }
  }

  EspResult<OggReadStats> build_result() const {
    if (failed.load(std::memory_order_acquire)) {
      return ESP_FAIL;
    }
    OggReadStats stats{
        .pcm_bytes_written = pcm_bytes_written.load(std::memory_order_acquire),
        .stopped_by_user = stop_requested.load(std::memory_order_acquire),
    };
    return stats;
  }

  static esp_gmf_err_io_t in_acquire(void* handle, esp_gmf_payload_t* load, uint32_t wanted_size,
                                     int /*wait_ticks*/) {
    auto* s = static_cast<Session*>(handle);
    if (!s || !load || !load->buf) return ESP_GMF_IO_FAIL;

    if (s->stop_requested.load(std::memory_order_acquire)) {
      load->valid_size = 0;
      load->is_done = true;
      return ESP_GMF_IO_OK;
    }

    auto dst = std::span<uint8_t>(reinterpret_cast<uint8_t*>(load->buf), wanted_size);
    switch (s->src_kind) {
      case SrcKind::Memory: {
        if (!s->mem_data || s->mem_offset >= s->mem_size) {
          load->valid_size = 0;
          load->is_done = true;
          return ESP_GMF_IO_OK;
        }
        const size_t chunk = std::min<size_t>(wanted_size, s->mem_size - s->mem_offset);
        std::memcpy(load->buf, s->mem_data + s->mem_offset, chunk);
        s->mem_offset += chunk;
        load->valid_size = static_cast<int>(chunk);
        load->is_done = (s->mem_offset >= s->mem_size);
        return ESP_GMF_IO_OK;
      }
      case SrcKind::File: {
        if (!s->file) return ESP_GMF_IO_FAIL;
        const size_t n = std::fread(load->buf, 1, wanted_size, s->file);
        load->valid_size = static_cast<int>(n);
        load->is_done = (n < wanted_size);
        return ESP_GMF_IO_OK;
      }
      case SrcKind::Callback: {
        if (!s->read_cb) return ESP_GMF_IO_FAIL;
        const int n = s->read_cb(dst, s->read_ctx);
        if (n < 0) {
          s->failed.store(true, std::memory_order_release);
          return ESP_GMF_IO_FAIL;
        }
        load->valid_size = n;
        load->is_done = (n == 0);
        return ESP_GMF_IO_OK;
      }
    }
    return ESP_GMF_IO_FAIL;
  }

  static esp_gmf_err_io_t out_release(void* handle, esp_gmf_payload_t* load, int /*wait_ticks*/) {
    auto* s = static_cast<Session*>(handle);
    if (!s || !s->sink || !load) return ESP_GMF_IO_FAIL;

    if (s->stop_requested.load(std::memory_order_acquire)) {
      return ESP_GMF_IO_OK;
    }
    if (load->valid_size > 0 && load->buf) {
      const size_t bytes = static_cast<size_t>(load->valid_size);
      const size_t samples = bytes / sizeof(int16_t);
      if (samples > 0) {
        const auto pcm =
            std::span<const int16_t>(reinterpret_cast<const int16_t*>(load->buf), samples);
        if (!s->sink->write(pcm, CancelToken{s->stop_requested})) {
          s->failed.store(true, std::memory_order_release);
          return ESP_GMF_IO_FAIL;
        }
        s->pcm_bytes_written.fetch_add(samples * sizeof(int16_t), std::memory_order_relaxed);
      }
    }
    return ESP_GMF_IO_OK;
  }

  static esp_gmf_err_t event_cb(esp_gmf_event_pkt_t* event, void* ctx) {
    if (!event || !ctx) return ESP_GMF_ERR_OK;
    auto* s = static_cast<Session*>(ctx);
    if (event->type == ESP_GMF_EVT_TYPE_CHANGE_STATE) {
      const auto st = static_cast<esp_gmf_event_state_t>(event->sub);
      if (st == ESP_GMF_EVENT_STATE_ERROR) {
        ESP_LOGE(TAG, "GMF playback pipeline error");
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
            main_loop.push_func(&OggReader::on_main_loop_done, s);
          }
        }
      }
    }
    return ESP_GMF_ERR_OK;
  }
};

OggReader::~OggReader() {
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

void OggReader::on_main_loop_done(void* arg) {
  auto* s = static_cast<Session*>(arg);
  if (!s) return;

  void (*cb)(EspResult<OggReadStats>, void*) = nullptr;
  void* cb_ctx = nullptr;
  EspResult<OggReadStats> result = ESP_FAIL;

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

EspResult<> OggReader::start_from_memory(std::span<const uint8_t> ogg_data, OggReaderConfig cfg) {
  if (ogg_data.empty()) return ESP_ERR_INVALID_ARG;
  if (session_) return ESP_ERR_INVALID_STATE;
  if (EspError err = ensure_decoder_registered()) return err;

  auto* s = new Session();
  s->src_kind = Session::SrcKind::Memory;
  s->mem_data = ogg_data.data();
  s->mem_size = ogg_data.size();
  session_ = s;
  return start(nullptr, nullptr, cfg);
}

EspResult<> OggReader::start_from_file(FILE* file, OggReaderConfig cfg) {
  if (!file) return ESP_ERR_INVALID_ARG;
  if (session_) return ESP_ERR_INVALID_STATE;
  if (EspError err = ensure_decoder_registered()) return err;

  auto* s = new Session();
  s->src_kind = Session::SrcKind::File;
  s->file = file;
  s->owns_file = false;
  session_ = s;
  return start(nullptr, nullptr, cfg);
}

EspResult<> OggReader::start_from_path(const char* path, OggReaderConfig cfg) {
  if (!path || !*path) return ESP_ERR_INVALID_ARG;
  if (session_) return ESP_ERR_INVALID_STATE;
  if (EspError err = ensure_decoder_registered()) return err;

  FILE* f = std::fopen(path, "rb");
  if (!f) {
    ESP_LOGE(TAG, "Failed to open Ogg file: %s", path);
    return ESP_ERR_NOT_FOUND;
  }

  auto* s = new Session();
  s->src_kind = Session::SrcKind::File;
  s->file = f;
  s->owns_file = true;
  session_ = s;
  return start(nullptr, nullptr, cfg);
}

EspResult<> OggReader::start(ReadCb read_cb, void* read_ctx, OggReaderConfig cfg) {
  Session* s = session_;
  if (!s) {
    if (!read_cb) return ESP_ERR_INVALID_ARG;
    if (EspError err = ensure_decoder_registered()) return err;
    s = new Session();
    s->src_kind = Session::SrcKind::Callback;
    s->read_cb = read_cb;
    s->read_ctx = read_ctx;
    session_ = s;
  }

  auto abort_start = [&](EspError err) -> EspResult<> {
    session_ = nullptr;
    delete s;
    return err;
  };

  s->owner = this;
  s->sink = &sink_;
  s->cfg = cfg;

  s->done_sem = xSemaphoreCreateBinary();
  if (!s->done_sem) return abort_start(ESP_ERR_NO_MEM);

  const uint32_t pref_rate = sink_.preferred_sample_rate_hz();
  const uint32_t target_rate = (pref_rate != 0) ? pref_rate : kOpusDecodeRateHz;
  const bool need_rate_cvt = (pref_rate != 0 && pref_rate != kOpusDecodeRateHz);

  if (EspError err = sink_.begin(target_rate, cfg.volume_pct, CancelToken{s->stop_requested})) {
    return abort_start(err.log(TAG, "AudioSink begin failed"));
  }
  s->sink_started = true;

  if (esp_gmf_pool_init(&s->pool) != ESP_GMF_ERR_OK) return abort_start(ESP_ERR_NO_MEM);

  esp_audio_simple_dec_cfg_t dec_cfg = DEFAULT_ESP_GMF_AUDIO_DEC_CONFIG();
  dec_cfg.dec_type = ESP_AUDIO_SIMPLE_DEC_TYPE_OGG;
  esp_gmf_element_handle_t dec_proto = nullptr;
  if (esp_gmf_audio_dec_init(&dec_cfg, &dec_proto) != ESP_GMF_ERR_OK ||
      esp_gmf_pool_register_element(s->pool, dec_proto, nullptr) != ESP_GMF_ERR_OK) {
    ESP_LOGE(TAG, "Failed to register GMF aud_dec");
    return abort_start(ESP_FAIL);
  }

  if (need_rate_cvt) {
    esp_ae_rate_cvt_cfg_t rate_cfg = DEFAULT_ESP_GMF_RATE_CVT_CONFIG();
    rate_cfg.src_rate = kOpusDecodeRateHz;
    rate_cfg.dest_rate = target_rate;
    rate_cfg.channel = 1;
    rate_cfg.bits_per_sample = 16;
    esp_gmf_element_handle_t rate_proto = nullptr;
    if (esp_gmf_rate_cvt_init(&rate_cfg, &rate_proto) != ESP_GMF_ERR_OK ||
        esp_gmf_pool_register_element(s->pool, rate_proto, nullptr) != ESP_GMF_ERR_OK) {
      ESP_LOGE(TAG, "Failed to register GMF aud_rate_cvt");
      return abort_start(ESP_FAIL);
    }
  }

  const char* elements_cvt[] = {"aud_dec", "aud_rate_cvt"};
  const char* elements_raw[] = {"aud_dec"};
  const esp_gmf_err_t pipe_err =
      need_rate_cvt
          ? esp_gmf_pool_new_pipeline(s->pool, nullptr, elements_cvt, 2, nullptr, &s->pipe)
          : esp_gmf_pool_new_pipeline(s->pool, nullptr, elements_raw, 1, nullptr, &s->pipe);
  if (pipe_err != ESP_GMF_ERR_OK) {
    ESP_LOGE(TAG, "Failed to create GMF playback pipeline");
    return abort_start(ESP_FAIL);
  }

  esp_gmf_element_handle_t head_el = nullptr;
  esp_gmf_element_handle_t tail_el = nullptr;
  esp_gmf_pipeline_get_el_by_name(s->pipe, "aud_dec", &head_el);
  esp_gmf_pipeline_get_el_by_name(s->pipe, need_rate_cvt ? "aud_rate_cvt" : "aud_dec", &tail_el);
  if (!head_el || !tail_el) return abort_start(ESP_FAIL);

  auto* in_port = static_cast<esp_gmf_port_handle_t>(NEW_ESP_GMF_PORT_IN_BYTE(
      reinterpret_cast<void*>(&Session::in_acquire), reinterpret_cast<void*>(&noop_release),
      nullptr, s, 1024, ESP_GMF_MAX_DELAY));
  auto* out_port = static_cast<esp_gmf_port_handle_t>(NEW_ESP_GMF_PORT_OUT_BYTE(
      reinterpret_cast<void*>(&noop_acquire), reinterpret_cast<void*>(&Session::out_release),
      nullptr, s, 2048, ESP_GMF_MAX_DELAY));
  if (!in_port || !out_port ||
      esp_gmf_element_register_in_port(head_el, in_port) != ESP_GMF_ERR_OK ||
      esp_gmf_element_register_out_port(tail_el, out_port) != ESP_GMF_ERR_OK) {
    ESP_LOGE(TAG, "Failed to register GMF playback ports");
    return abort_start(ESP_FAIL);
  }

  esp_gmf_task_cfg_t task_cfg = DEFAULT_ESP_GMF_TASK_CONFIG();
  task_cfg.thread.stack = cfg.task_stack_bytes;
  task_cfg.thread.prio = cfg.task_priority;
  task_cfg.thread.core = cfg.task_core;
  task_cfg.thread.stack_in_ext = false;
  task_cfg.name = "gmf_play";
  if (esp_gmf_task_init(&task_cfg, &s->task) != ESP_GMF_ERR_OK ||
      esp_gmf_pipeline_bind_task(s->pipe, s->task) != ESP_GMF_ERR_OK ||
      esp_gmf_pipeline_set_event(s->pipe, &Session::event_cb, s) != ESP_GMF_ERR_OK ||
      esp_gmf_pipeline_loading_jobs(s->pipe) != ESP_GMF_ERR_OK) {
    ESP_LOGE(TAG, "Failed to initialize GMF playback task/pipeline");
    return abort_start(ESP_FAIL);
  }

  ESP_LOGI(TAG, "Playing Ogg Opus (target=%u Hz, rate_cvt=%d, vol=%u%%)",
           static_cast<unsigned>(target_rate), need_rate_cvt, static_cast<unsigned>(cfg.volume_pct));
  if (esp_gmf_pipeline_run(s->pipe) != ESP_GMF_ERR_OK) {
    ESP_LOGE(TAG, "esp_gmf_pipeline_run failed");
    return abort_start(ESP_FAIL);
  }

  return ESP_OK;
}

void OggReader::request_stop() {
  if (session_) {
    session_->stop_requested.store(true, std::memory_order_release);
  }
}

EspResult<OggReadStats> OggReader::wait() {
  if (!session_) return ESP_ERR_INVALID_STATE;
  Session* s = session_;
  if (s->done_sem) {
    xSemaphoreTake(s->done_sem, portMAX_DELAY);
  }
  EspResult<OggReadStats> result = ESP_FAIL;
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

bool OggReader::is_running() const { return session_ != nullptr; }

bool OggReader::stop_requested() const {
  return session_ && session_->stop_requested.load(std::memory_order_acquire);
}

#endif  // HALPP_HAS_GMF_OGG_READER

}  // namespace halpp::audio
