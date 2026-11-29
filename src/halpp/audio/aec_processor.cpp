#include "halpp/audio/aec_processor.hpp"

#include <cinttypes>
#include <cmath>
#include <cstring>
#include <esp_aec.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "halpp/audio/microphone.hpp"

namespace halpp::audio {

namespace {
constexpr const char TAG[] = "HALPP_AEC";
}  // namespace

AecProcessor::~AecProcessor() {
  end();
}

EspResult<> AecProcessor::begin(const AecProcessorConfig& cfg) {
  if (is_running_) return ESP_OK;

  if (mic_.config().sample_rate != 16000) {
    ESP_LOGE(TAG, "FD AEC requires 16 kHz sample rate (got %" PRIu32 " Hz)",
             mic_.config().sample_rate);
    return ESP_ERR_INVALID_ARG;
  }

  if (cfg.tdm_slots == 0 || cfg.mic_slot >= cfg.tdm_slots || cfg.ref_slot >= cfg.tdm_slots) {
    return ESP_ERR_INVALID_ARG;
  }

  if (EspError err = mic_.start_rx()) {
    return err.log(TAG, "Failed to start microphone RX");
  }

  cfg_ = cfg;

  aec_config_t aec_cfg = {
      .mic_num = 1,
      .ref_num = 1,
      .out_num = 1,
      .filter_length = cfg.filter_len,
      .sample_rate = static_cast<int>(mic_.config().sample_rate),
      .caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT,
      .mode = cfg.high_perf ? AEC_MODE_FD_HIGH_PERF : AEC_MODE_FD_LOW_COST,
      .nlp_level = AEC_NLP_LEVEL_NORMAL,  // AEC_NLP_LEVEL_AGGR,
  };

  aec_handle_t* handle = aec_create_from_config(&aec_cfg);
  if (!handle) {
    mic_.end_rx();
    return EspError(ESP_ERR_NO_MEM).log(TAG, "aec_create_from_config failed");
  }
  aec_ = handle;

  const int chunk_samples = aec_get_chunksize(handle);
  if (chunk_samples <= 0) {
    end();
    return EspError(ESP_FAIL).log(TAG, "Invalid AEC chunksize (aec_get_chunksize < 0)");
  }
  frame_samples_ = static_cast<size_t>(chunk_samples);

  const size_t mono_bytes = frame_samples_ * sizeof(int16_t);
  tdm_buf_bytes_ = frame_samples_ * cfg_.tdm_slots * sizeof(int16_t);
  tdm_filled_bytes_ = 0;

  // Keep the 3 small 16-byte-aligned SIMD buffers (~3 KB total) in fast internal DRAM,
  // and put the larger raw TDM staging buffer in PSRAM.
  mic_buf_ = static_cast<int16_t*>(
      heap_caps_aligned_alloc(16, mono_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  ref_buf_ = static_cast<int16_t*>(
      heap_caps_aligned_alloc(16, mono_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  out_buf_ = static_cast<int16_t*>(
      heap_caps_aligned_alloc(16, mono_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  tdm_buf_ =
      static_cast<uint8_t*>(heap_caps_malloc(tdm_buf_bytes_, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));

  if (!mic_buf_ || !ref_buf_ || !out_buf_ || !tdm_buf_) {
    end();
    mic_.end_rx();
    return EspError(ESP_ERR_NO_MEM).log(TAG, "Failed to allocate AEC audio buffers");
  }

  is_running_ = true;
  ESP_LOGI(TAG, "AEC started (mode=%s, frame=%zu samples, mic_slot=%u, ref_slot=%u)",
           cfg_.high_perf ? "FD_HIGH_PERF" : "FD_LOW_COST", frame_samples_, cfg_.mic_slot,
           cfg_.ref_slot);
  return ESP_OK;
}

void AecProcessor::end() {
  if (aec_) {
    aec_destroy(static_cast<aec_handle_t*>(aec_));
    aec_ = nullptr;
  }

  if (mic_buf_) {
    heap_caps_free(mic_buf_);
    mic_buf_ = nullptr;
  }
  if (ref_buf_) {
    heap_caps_free(ref_buf_);
    ref_buf_ = nullptr;
  }
  if (out_buf_) {
    heap_caps_free(out_buf_);
    out_buf_ = nullptr;
  }
  if (tdm_buf_) {
    heap_caps_free(tdm_buf_);
    tdm_buf_ = nullptr;
  }

  frame_samples_ = 0;
  tdm_buf_bytes_ = 0;
  tdm_filled_bytes_ = 0;

  if (is_running_) {
    is_running_ = false;
    mic_.end_rx();
  }
}

EspResult<size_t> AecProcessor::read(int16_t* mono_samples, size_t max_samples,
                                     uint32_t timeout_ms) {
  if (!is_running_ || !mono_samples || max_samples < frame_samples_) {
    return EspError(ESP_ERR_INVALID_STATE);
  }

  const TickType_t start_ticks = xTaskGetTickCount();
  const TickType_t budget_ticks = pdMS_TO_TICKS(timeout_ms);

  // Fill one complete interleaved TDM frame before running AEC
  while (tdm_filled_bytes_ < tdm_buf_bytes_) {
    uint32_t remaining_ms = 0;
    if (timeout_ms > 0) {
      const TickType_t elapsed = xTaskGetTickCount() - start_ticks;
      if (elapsed >= budget_ticks) break;
      remaining_ms = pdTICKS_TO_MS(budget_ticks - elapsed);
    }

    EspResult<size_t> res =
        mic_.read(tdm_buf_ + tdm_filled_bytes_, tdm_buf_bytes_ - tdm_filled_bytes_, remaining_ms);
    if (!res) return res;

    tdm_filled_bytes_ += *res;
    if (*res == 0 || timeout_ms == 0) break;
  }

  if (tdm_filled_bytes_ < tdm_buf_bytes_) {
    return size_t{0};  // Timed out before a full frame arrived; partial bytes stay preserved
  }
  tdm_filled_bytes_ = 0;

  // De-interleave MIC1 and MIC3 (speaker AEC reference) into 16-byte aligned buffers
  const auto* tdm_samples = reinterpret_cast<const int16_t*>(tdm_buf_);
  const size_t stride = cfg_.tdm_slots;
  const size_t mic_off = cfg_.mic_slot;
  const size_t ref_off = cfg_.ref_slot;

  for (size_t i = 0; i < frame_samples_; ++i) {
    const size_t base = i * stride;
    mic_buf_[i] = tdm_samples[base + mic_off];
    ref_buf_[i] = tdm_samples[base + ref_off];
  }

  aec_process(static_cast<aec_handle_t*>(aec_), mic_buf_, ref_buf_, out_buf_);
  static uint32_t dbg_cnt = 0;
  if (++dbg_cnt % 31 == 0) {
    auto rms = [&](const int16_t* p) {
      uint64_t s = 0;
      for (size_t i = 0; i < frame_samples_; ++i) s += static_cast<uint64_t>(int32_t{p[i]} * p[i]);
      return static_cast<uint32_t>(std::sqrt(static_cast<float>(s) / frame_samples_));
    };
    int16_t mn = 32767, mx = -32768;
    int64_t sum = 0;
    uint64_t s2_sq = 0;
    for (size_t i = 0; i < frame_samples_; ++i) {
      int16_t v = mic_buf_[i];
      if (v < mn) mn = v;
      if (v > mx) mx = v;
      sum += v;
      int32_t m2 = tdm_samples[i * stride + 2];
      s2_sq += static_cast<uint64_t>(m2 * m2);
    }
    uint32_t mic2_rms =
        static_cast<uint32_t>(std::sqrt(static_cast<float>(s2_sq) / frame_samples_));
    ESP_LOGI(TAG,
             "AEC RMS mic=%" PRIu32 " (min=%d max=%d mean=%ld) mic2=%" PRIu32 " ref=%" PRIu32
             " out=%" PRIu32,
             rms(mic_buf_), mn, mx, static_cast<long>(sum / frame_samples_), mic2_rms,
             rms(ref_buf_), rms(out_buf_));
  }
  std::memcpy(mono_samples, out_buf_, frame_samples_ * sizeof(int16_t));
  return frame_samples_;
}

}  // namespace halpp::audio