#include <algorithm>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <iterator>

#include "halpp/audio/mixer.hpp"
#include "halpp/audio/tts.hpp"

static constexpr char TAG[] = "halpp::tts";

namespace halpp::audio {

EspResult<> MixerSpeechSink::begin(uint32_t sample_rate_hz, uint8_t volume_pct,
                                   CancelToken cancel) {
  if (!mixer_.is_running()) return ESP_ERR_INVALID_STATE;
  if (cancel.requested()) return ESP_ERR_NOT_FINISHED;
  if (stream_id_ < 0) {
    stream_id_ = mixer_.acquire_stream(/*apply_master_volume=*/true, sample_rate_hz,
                                       /*channels=*/1, /*bits_per_sample=*/16);
    if (stream_id_ < 0) return EspError(ESP_ERR_NO_MEM).log(TAG, "No free Mixer stream");
  }
  mixer_.set_stream_gain(stream_id_, static_cast<float>(volume_pct) / 100.0f);
  return ESP_OK;
}

bool MixerSpeechSink::write(std::span<const int16_t> pcm, CancelToken /*cancel*/) {
  // write_chunk() is all-or-nothing: it returns either pcm.size() or 0 on failure.
  return mixer_.write_chunk(stream_id_, pcm.data(), pcm.size()) == pcm.size();
}

void MixerSpeechSink::drain(CancelToken cancel) {
  // release_stream() flushes whatever is still buffered, so wait for the stream's ringbuffer to
  // empty. A short pad of silence first ensures any partial render frame left behind is silence.
  static constexpr int16_t kSilence[256] = {};
  (void)mixer_.write_chunk(stream_id_, kSilence, std::size(kSilence));

  constexpr uint32_t kPollMs = 20;
  const uint32_t budget_ms = std::min<uint32_t>(mixer_.stream_latency_ms(stream_id_), 2000) + 100;
  for (uint32_t waited = 0; waited < budget_ms && !cancel.requested(); waited += kPollMs) {
    if (mixer_.stream_latency_ms(stream_id_) == 0) break;
    vTaskDelay(pdMS_TO_TICKS(kPollMs) + 1);
  }
}

void MixerSpeechSink::end() {
  if (stream_id_ >= 0) {
    mixer_.release_stream(stream_id_);
    stream_id_ = -1;
  }
}

EspResult<> speak_blocking(Mixer& mixer, const char* text, uint8_t volume_pct) {
  MixerSpeechSink sink{mixer};
  return SpeechHandle{sink}.speak_blocking(text, volume_pct);
}

}  // namespace halpp::audio
