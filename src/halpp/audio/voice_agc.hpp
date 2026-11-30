#pragma once

#include <cstring>
#include <esp_agc.h>
#include <esp_log.h>

namespace halpp::audio {

class VoiceAgc {
 public:
  // mode: 3 = Fixed Digital (steady gain + soft limiter; best with AEC / walkie-talkies)
  //       2 = Adaptive Digital (auto-boosts whispers, can pump room noise during silence)
  // gain_db:           0..90 dB boost (start with 12 dB)
  // target_level_dbfs: 0..31 dB below full scale (3 = -3 dBFS ceiling)
  VoiceAgc(int sample_rate, agc_mode_t mode = AGC_MODE_3, int gain_db = 12,
           int target_level_dbfs = 3)
      : sample_rate_(sample_rate), chunk_samples_(sample_rate / 100) {
    handle_ = esp_agc_open(mode, sample_rate_);
    if (handle_) {
      set_agc_config(handle_, gain_db, /*limiter_enable=*/1, target_level_dbfs);
    } else {
      ESP_LOGE("HALPP_AGC", "esp_agc_open failed");
    }
  }

  ~VoiceAgc() {
    if (handle_) {
      esp_agc_close(handle_);  // Intentional esp-sr spelling ("clse", no 'o')
      handle_ = nullptr;
    }
  }

  // Processes a 20 ms (or any 10 ms-multiple) mono buffer in-place.
  void process(int16_t* pcm, size_t num_samples) {
    if (!handle_) return;
    int16_t out_chunk[160];  // 10 ms @ 16 kHz (use 480 if 48 kHz)
    for (size_t offset = 0; offset + chunk_samples_ <= num_samples; offset += chunk_samples_) {
      esp_agc_process(handle_, pcm + offset, out_chunk, chunk_samples_, sample_rate_);
      std::memcpy(pcm + offset, out_chunk, chunk_samples_ * sizeof(int16_t));
    }
  }

  VoiceAgc(const VoiceAgc&) = delete;
  VoiceAgc& operator=(const VoiceAgc&) = delete;

 private:
  void* handle_ = nullptr;
  int sample_rate_ = 16000;
  int chunk_samples_ = 160;
};

}  // namespace halpp::audio