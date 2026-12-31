#pragma once

#include <atomic>
#include <cstdint>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "espbase/esp_result.hpp"
#include "halpp/audio/speaker.hpp"
#include "halpp/config.hpp"

namespace halpp::audio {

// Interruptible TTS playback handle driving a halpp::audio::Speaker (e.g. Es8311, GenericSpeaker)
// with optional switched audio rail control (BoardPower::set_audio_power) and PM locking.
//
// Passing an already-running handle to speak_async() cancels and joins the previous utterance
// before starting the new one. When keep_warm is enabled, the audio power rail and speaker TX
// stay active between utterances to avoid codec startup latency on interactive menus.
// Destroying the handle cancels any running utterance and powers down the speaker/audio rail.
class SpeechHandle {
 public:
  explicit constexpr SpeechHandle(Speaker& speaker) : speaker_(&speaker) {}
  ~SpeechHandle() { release_audio(); }

  SpeechHandle(const SpeechHandle&) = delete;
  SpeechHandle& operator=(const SpeechHandle&) = delete;

  // Keeps the audio power rail and speaker TX powered on between utterances on this handle.
  // Disabling powers off any warm audio session once idle.
  void set_keep_warm(bool enable);

  // Non-blocking cancellation request for any utterance running on this handle.
  void cancel() { cancel_requested_.store(true, std::memory_order_release); }

  // Blocks until any running utterance on this handle completes (or finishes aborting).
  EspResult<> wait();

  // Cancels any running utterance on this handle and waits for it to stop.
  void cancel_and_wait() {
    cancel();
    (void)wait();
  }

  // Cancels any running utterance and powers down the speaker + audio rail if held warm.
  void release_audio();

  // Speaks synchronously on this handle, reusing the warm speaker if enabled (and keeping it warm
  // afterward when keep_warm is true).
  EspResult<> speak_blocking(const char* text,
                             uint8_t volume_pct = halpp::config::Audio::DEFAULT_VOLUME);

  bool is_running() const;

 private:
  friend EspResult<> speak_async(SpeechHandle& handle, const char* text, uint8_t volume_pct);
  static void worker_entry(void* arg);

  EspResult<> speak_on_handle(const char* text, uint8_t volume_pct,
                              const std::atomic<bool>* cancel_flag);
  EspResult<> ensure_audio_ready(uint8_t volume_pct, const std::atomic<bool>* cancel_flag);
  void teardown_audio();

  Speaker* speaker_ = nullptr;
  bool keep_warm_ = false;
  bool audio_powered_ = false;
  uint8_t last_volume_pct_ = 0;

  std::atomic<bool> cancel_requested_{false};
  SemaphoreHandle_t done_sem_ = nullptr;
  esp_err_t result_ = ESP_OK;
  uint8_t volume_pct_ = halpp::config::Audio::DEFAULT_VOLUME;
  char text_[96] = {};
};

// Powers up the audio rail (if configured) and speaker, synthesizes and streams the English
// utterance via sanoTTS, then powers the speaker and audio rail back off.
EspResult<> speak_blocking(Speaker& speaker, const char* text,
                           uint8_t volume_pct = halpp::config::Audio::DEFAULT_VOLUME);

// Starts speaking the utterance asynchronously on `handle`. If `handle` already has an utterance
// running, it is cancelled and joined before starting the new utterance.
EspResult<> speak_async(SpeechHandle& handle, const char* text,
                        uint8_t volume_pct = halpp::config::Audio::DEFAULT_VOLUME);

}  // namespace halpp::audio

namespace halpp {
using audio::speak_async;
using audio::speak_blocking;
using audio::SpeechHandle;
}  // namespace halpp
