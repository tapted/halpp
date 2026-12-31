#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

#include "espbase/esp_result.hpp"
#include "halpp/config.hpp"

// FreeRTOS: `SemaphoreHandle_t` is `struct QueueDefinition*`. Forward-declared so this header
// does not pull in FreeRTOS.
struct QueueDefinition;

namespace halpp::audio {

class Speaker;
class Mixer;

// Read-only view of a cancellation flag. A default-constructed token is never cancelled and marks
// the operation as non-interruptible (e.g. SpeechHandle::speak_blocking()).
class CancelToken {
 public:
  constexpr CancelToken() = default;
  explicit constexpr CancelToken(const std::atomic<bool>& flag) : flag_(&flag) {}

  bool requested() const { return flag_ && flag_->load(std::memory_order_acquire); }
  constexpr bool interruptible() const { return flag_ != nullptr; }

 private:
  const std::atomic<bool>* flag_ = nullptr;
};

// Destination for synthesized speech: mono, 16-bit PCM at the rate passed to begin().
//
// SpeechHandle drives a sink as: begin() -> write()* -> drain() (only if not cancelled) and then
// end() (unless the handle is kept warm). write() is called once per synthesized chunk, so the
// virtual dispatch cost is negligible next to synthesis and the blocking audio write itself.
// Cancellation is checked by the caller around every write(); sinks only need `cancel` to bound
// their own blocking waits.
class SpeechSink {
 public:
  // Prepares the sink to accept PCM. Called before every utterance, so it must be cheap when the
  // sink is already active (keep-warm). On failure the sink must leave itself idle.
  virtual EspResult<> begin(uint32_t sample_rate_hz, uint8_t volume_pct, CancelToken cancel) = 0;

  // Queues `pcm` for playback. Returns false to abort the utterance.
  virtual bool write(std::span<const int16_t> pcm, CancelToken cancel) = 0;

  // Lets the tail of a completed utterance play out before end() may cut it off.
  virtual void drain(CancelToken cancel) = 0;

  // Releases any audio session held by the sink. Must be idempotent.
  virtual void end() = 0;

 protected:
  constexpr SpeechSink() = default;
  ~SpeechSink() = default;
  SpeechSink(const SpeechSink&) = delete;
  SpeechSink& operator=(const SpeechSink&) = delete;
};

// Plays speech directly on a Speaker. If the Speaker is idle, the sink powers the optional
// BoardPower audio rail and starts TX itself (and stops both in end()); a Speaker that is already
// running is left as-is. Also applies hardware volume and flushes trailing I2S DMA silence.
// The Speaker must be configured for 16-bit mono at the synthesizer's sample rate; use
// MixerSpeechSink for any other output format.
class SpeakerSpeechSink final : public SpeechSink {
 public:
  explicit constexpr SpeakerSpeechSink(Speaker& speaker) : speaker_(speaker) {}
  ~SpeakerSpeechSink() { end(); }

  EspResult<> begin(uint32_t sample_rate_hz, uint8_t volume_pct, CancelToken cancel) override;
  bool write(std::span<const int16_t> pcm, CancelToken cancel) override;
  void drain(CancelToken cancel) override;
  void end() override;

 private:
  Speaker& speaker_;
  bool started_tx_ = false;
  bool audio_powered_ = false;
  uint8_t volume_pct_ = 0;
};

// Mixes speech into an already-running Mixer through its own mono 16-bit stream (resampled by
// the Mixer), leaving the shared Mixer and Speaker running. `volume_pct` is applied as the stream
// gain (on top of the Mixer's master volume). Implemented in tts_mixer_sink.cpp so that builds
// listing halpp sources explicitly only need mixer.cpp when they use this sink.
class MixerSpeechSink final : public SpeechSink {
 public:
  explicit constexpr MixerSpeechSink(Mixer& mixer) : mixer_(mixer) {}
  ~MixerSpeechSink() { end(); }

  EspResult<> begin(uint32_t sample_rate_hz, uint8_t volume_pct, CancelToken cancel) override;
  bool write(std::span<const int16_t> pcm, CancelToken cancel) override;
  void drain(CancelToken cancel) override;
  void end() override;

 private:
  Mixer& mixer_;
  int stream_id_ = -1;
};

// Interruptible offline (sanoTTS) speech playback into a SpeechSink, holding CPU-frequency and
// no-light-sleep PM locks while speaking. The sink must outlive the handle.
//
//   SpeakerSpeechSink sink{speaker};   // or MixerSpeechSink sink{mixer};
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

  explicit constexpr SpeechHandle(SpeechSink& sink) : sink_(sink) {}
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

  SpeechSink& sink_;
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
