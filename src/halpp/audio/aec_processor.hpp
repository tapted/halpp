#pragma once

#include <cstddef>
#include <cstdint>

#include "espbase/esp_result.hpp"
#include "halpp/config.hpp"

namespace halpp::audio {

class Microphone;

struct AecProcessorConfig {
  uint8_t filter_len = 4;                                  // Recommended tail length for ESP32-S3
  uint8_t tdm_slots = halpp::config::Audio::RX_TDM_SLOTS;  // 4-slot TDM from ES7210
  uint8_t mic_slot = 0;                                    // Slot 0 = MIC1
  uint8_t ref_slot = 1;    // Slot 1 = MIC3 (hardware speaker AEC loopback on 1.85C V2)
  bool high_perf = false;  // false = AEC_MODE_FD_LOW_COST (recommended), true = HIGH_PERF
};

class AecProcessor {
 public:
  explicit constexpr AecProcessor(Microphone& mic) : mic_(mic) {}
  ~AecProcessor();

  EspResult<> begin(const AecProcessorConfig& cfg = {});
  void end();

  bool is_running() const { return is_running_; }
  size_t frame_size() const { return frame_samples_; }

  // Reads one echo-cancelled 16-bit mono 16 kHz PCM frame into `mono_samples`.
  // `max_samples` must be >= frame_size() (512 samples in FD mode).
  // Returns frame_size() on success, or 0 if timed out before a full frame arrived.
  EspResult<size_t> read(int16_t* mono_samples, size_t max_samples, uint32_t timeout_ms = 100);

 private:
  Microphone& mic_;
  bool is_running_ = false;
  AecProcessorConfig cfg_{};

  void* aec_ = nullptr;  // Opaque aec_handle_t* to keep esp_aec.h out of the header
  size_t frame_samples_ = 0;

  // 16-byte aligned buffers required by ESP32-S3 SIMD AEC kernels
  int16_t* mic_buf_ = nullptr;
  int16_t* ref_buf_ = nullptr;
  int16_t* out_buf_ = nullptr;

  // PSRAM staging buffer for raw interleaved TDM frames from I2S
  uint8_t* tdm_buf_ = nullptr;
  size_t tdm_buf_bytes_ = 0;
  size_t tdm_filled_bytes_ = 0;

  AecProcessor(const AecProcessor&) = delete;
  AecProcessor& operator=(const AecProcessor&) = delete;
};

}  // namespace halpp::audio