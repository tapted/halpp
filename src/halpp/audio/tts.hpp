#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "espbase/esp_result.hpp"
#include "halpp/audio/audio_sink.hpp"
#include "halpp/config.hpp"

// FreeRTOS: `SemaphoreHandle_t` is `struct QueueDefinition*`. Forward-declared so this header
// does not pull in FreeRTOS.
struct QueueDefinition;

namespace halpp::audio {

// Backwards-compatible aliases for the generalized AudioSink types in audio_sink.hpp.
using SpeechSink = AudioSink;
using SpeakerSpeechSink = SpeakerAudioSink;
using MixerSpeechSink = MixerAudioSink;

// Interruptible offline (sanoTTS) speech playback into an AudioSink, holding CPU-frequency and
// no-light-sleep PM locks while speaking. The sink must outlive the handle.
//
//   SpeakerAudioSink sink{speaker};   // or MixerAudioSink sink{mixer};
//   SpeechHandle tts{sink};
//   tts.speak_async("Your turn");
//
// Starting a new utterance cancels and joins any running one. With keep_warm enabled, the sink's
// audio session (Speaker TX + audio rail, or Mixer stream) stays active between utterances.
// Destroying the handle cancels any running utterance and ends the sink's session.
//
// For ESP32-S3 builds with PSRAM (CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY=y), pass
// `LDFRAGMENTS "${HALPP_DIR}/halpp/audio/sanotts.lf"` to `idf_component_register()` so
// sanoTTS's scalar working buffers (~75 KiB) live in PSRAM while keeping its PIE SIMD
// scratchpad (`g_scr`, ~8 KiB) in internal SRAM.
class SpeechHandle {
 public:
  // Longest utterance accepted by speak_async(); longer text is truncated (with a warning).
  static constexpr size_t kMaxAsyncTextLen = 127;

  explicit constexpr SpeechHandle(AudioSink& sink) : sink_(sink) {}
  ~SpeechHandle();

  SpeechHandle(const SpeechHandle&) = delete;
  SpeechHandle& operator=(const SpeechHandle&) = delete;

  // Speaks synchronously on the calling task (not interruptible by cancel()).
  EspResult<> speak_blocking(const char* text,
                             uint8_t volume_pct = halpp::config::Audio::DEFAULT_VOLUME);

  // Starts speaking on a background task. The text is copied (see kMaxAsyncTextLen).
  EspResult<> speak_async(const char* text,
                          uint8_t volume_pct = halpp::config::Audio::DEFAULT_VOLUME);

  // Non-blocking cancellation request for a running speak_async() utterance.
  void cancel() { cancel_requested_.store(true, std::memory_order_release); }

  // Blocks until a running speak_async() utterance completes (or finishes aborting) and returns
  // its result.
  EspResult<> wait();

  // Cancels any running utterance and waits for it to stop.
  void cancel_and_wait() {
    cancel();
    (void)wait();
  }

  // Cancels any running utterance and ends the sink's session, even when kept warm.
  void release_audio();

  // Keeps the sink's audio session active between utterances. Disabling ends it once idle.
  void set_keep_warm(bool enable);

  bool is_running() const;

 private:
  static void worker_entry(void* arg);
  EspResult<> speak(const char* text, uint8_t volume_pct, CancelToken cancel);

  AudioSink& sink_;
  bool keep_warm_ = false;

  std::atomic<bool> cancel_requested_{false};
  QueueDefinition* done_sem_ = nullptr;
  esp_err_t result_ = ESP_OK;
  uint8_t volume_pct_ = halpp::config::Audio::DEFAULT_VOLUME;
  char text_[kMaxAsyncTextLen + 1] = {};
};

// One-shot synchronous helpers: speak `text` on `speaker` (powering it up and down around the
// utterance) or into a running `mixer`.
EspResult<> speak_blocking(Speaker& speaker, const char* text,
                           uint8_t volume_pct = halpp::config::Audio::DEFAULT_VOLUME);
EspResult<> speak_blocking(Mixer& mixer, const char* text,
                           uint8_t volume_pct = halpp::config::Audio::DEFAULT_VOLUME);

inline EspResult<> speak_async(SpeechHandle& handle, const char* text,
                               uint8_t volume_pct = halpp::config::Audio::DEFAULT_VOLUME) {
  return handle.speak_async(text, volume_pct);
}

}  // namespace halpp::audio

namespace halpp {
using audio::MixerSpeechSink;
using audio::speak_async;
using audio::speak_blocking;
using audio::SpeakerSpeechSink;
using audio::SpeechHandle;
using audio::SpeechSink;
}  // namespace halpp
