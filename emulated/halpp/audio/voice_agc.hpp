#pragma once

#include <cstddef>
#include <cstdint>

enum agc_mode_t {
  AGC_MODE_0 = 0,
  AGC_MODE_1 = 1,
  AGC_MODE_2 = 2,
  AGC_MODE_3 = 3,
};

namespace halpp::audio {

class VoiceAgc {
 public:
  VoiceAgc(int /*sample_rate*/, agc_mode_t /*mode*/ = AGC_MODE_3, int /*gain_db*/ = 12,
           int /*target_level_dbfs*/ = 3) {}
  ~VoiceAgc() = default;

  void process(int16_t* /*pcm*/, size_t /*num_samples*/) {}

  VoiceAgc(const VoiceAgc&) = delete;
  VoiceAgc& operator=(const VoiceAgc&) = delete;
};

}  // namespace halpp::audio
