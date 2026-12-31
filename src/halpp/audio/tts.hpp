#pragma once

#include <algorithm>
#include <atomic>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <type_traits>

#include "espbase/esp_result.hpp"
#include "espbase/pm_lock.hpp"
#include "halpp/audio/mixer.hpp"
#include "halpp/audio/speaker.hpp"
#include "halpp/config.hpp"

namespace halpp::audio {

namespace detail {

using PcmSinkFn = int (*)(const int16_t* samples, size_t count, void* user);

uint32_t tts_sample_rate_hz();
void tts_delay_ms(uint32_t ms);
bool tts_start_async_task(void (*entry)(void*), void* arg);
[[noreturn]] void tts_finish_async_task(SemaphoreHandle_t done_sem);
EspResult<> tts_synthesize_pcm(const char* text, PcmSinkFn sink, void* user, uint8_t volume_pct,
                               bool is_async);

template <typename T>
using NormalizedSpeechOutput = std::conditional_t<std::derived_from<T, Speaker>, Speaker, T>;

}  // namespace detail

// Compile-time output adapter trait for BasicSpeechHandle<Output>.
// Specializations provide:
//   - EspResult<> ensure_ready(uint8_t volume_pct, uint32_t sample_rate_hz,
//                              const std::atomic<bool>* cancel_flag);
//   - int write_pcm(const int16_t* samples, size_t count, const std::atomic<bool>* cancel_flag);
//   - void flush_tail(const std::atomic<bool>* cancel_flag);
//   - void teardown();
template <typename Output>
struct SpeechOutput;

// Direct Speaker output: manages optional BoardPower audio rail, Speaker TX lifecycle,
// hardware volume, and trailing I2S DMA silence flush.
template <>
struct SpeechOutput<Speaker> {
  explicit constexpr SpeechOutput(Speaker& speaker) : speaker_(&speaker) {}

  EspResult<> ensure_ready(uint8_t volume_pct, uint32_t sample_rate_hz,
                           const std::atomic<bool>* cancel_flag);
  int write_pcm(const int16_t* samples, size_t count, const std::atomic<bool>* cancel_flag);
  void flush_tail(const std::atomic<bool>* cancel_flag);
  void teardown();

 private:
  Speaker* speaker_ = nullptr;
  bool audio_powered_ = false;
  uint8_t last_volume_pct_ = 0;
};

// Mixer output: acquires a mono 16-bit stream at the synthesizer's native sample rate from an
// already-running halpp::audio::Mixer and writes PCM chunks into it without tearing down the
// shared Mixer or Speaker. Inline so Speaker-only builds never link mixer.cpp.
template <>
struct SpeechOutput<Mixer> {
  explicit constexpr SpeechOutput(Mixer& mixer) : mixer_(&mixer) {}

  inline EspResult<> ensure_ready(uint8_t /*volume_pct*/, uint32_t sample_rate_hz,
                                  const std::atomic<bool>* cancel_flag) {
    if (!mixer_ || !mixer_->is_running()) return ESP_ERR_INVALID_STATE;
    if (cancel_flag && cancel_flag->load(std::memory_order_acquire)) return ESP_ERR_NOT_FINISHED;
    if (stream_id_ < 0) {
      stream_id_ = mixer_->acquire_stream(true, sample_rate_hz, 1, 16);
      if (stream_id_ < 0) return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
  }

  inline int write_pcm(const int16_t* samples, size_t count,
                       const std::atomic<bool>* cancel_flag) {
    if (!mixer_ || stream_id_ < 0 || !samples || count == 0) return 0;
    if (cancel_flag && cancel_flag->load(std::memory_order_acquire)) return 1;
    if (mixer_->write_chunk(stream_id_, samples, count) != count) return 1;
    return (cancel_flag && cancel_flag->load(std::memory_order_acquire)) ? 1 : 0;
  }

  inline void flush_tail(const std::atomic<bool>* cancel_flag) {
    if (!mixer_ || stream_id_ < 0) return;
    // Let buffered audio drain if we are not cancelled (matters when keep_warm is false).
    const uint32_t latency_ms = std::min<uint32_t>(mixer_->stream_latency_ms(stream_id_), 500);
    for (uint32_t waited = 0; waited < latency_ms; waited += 20) {
      if (cancel_flag && cancel_flag->load(std::memory_order_acquire)) break;
      detail::tts_delay_ms(std::min<uint32_t>(20, latency_ms - waited));
    }
  }

  inline void teardown() {
    if (mixer_ && stream_id_ >= 0) {
      mixer_->release_stream(stream_id_);
      stream_id_ = -1;
    }
  }

 private:
  Mixer* mixer_ = nullptr;
  int stream_id_ = -1;
};

// Interruptible TTS playback handle driving a compile-time selected audio Output (e.g.
// halpp::audio::Speaker or halpp::audio::Mixer) with PM locking.
//
// For ESP32-S3 builds with PSRAM (CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY=y), pass
// `LDFRAGMENTS "${HALPP_DIR}/halpp/audio/sanotts.lf"` to `idf_component_register()` so
// sanoTTS's scalar working buffers (~75 KiB) live in PSRAM while keeping its PIE SIMD
// scratchpad (`g_scr`, ~8 KiB) in internal SRAM.
//
// Passing an already-running handle to speak_async() cancels and joins the previous utterance
// before starting the new one. When keep_warm is enabled, the output session (Speaker TX + audio
// rail, or Mixer stream) stays active between utterances. Destroying the handle cancels any
// running utterance and releases the output session.
template <typename Output = Speaker>
class BasicSpeechHandle {
 public:
  explicit constexpr BasicSpeechHandle(Output& output) : output_(output) {}
  ~BasicSpeechHandle() { release_audio(); }

  BasicSpeechHandle(const BasicSpeechHandle&) = delete;
  BasicSpeechHandle& operator=(const BasicSpeechHandle&) = delete;

  // Keeps the output session active between utterances on this handle.
  // Disabling releases any warm audio session once idle.
  void set_keep_warm(bool enable) {
    if (keep_warm_ == enable) return;
    cancel_and_wait();
    keep_warm_ = enable;
    if (!keep_warm_) {
      output_.teardown();
    }
  }

  // Non-blocking cancellation request for any utterance running on this handle.
  void cancel() { cancel_requested_.store(true, std::memory_order_release); }

  // Blocks until any running utterance on this handle completes (or finishes aborting).
  EspResult<> wait() {
    if (done_sem_) {
      xSemaphoreTake(done_sem_, portMAX_DELAY);
      vSemaphoreDelete(done_sem_);
      done_sem_ = nullptr;
    }
    return result_;
  }

  // Cancels any running utterance on this handle and waits for it to stop.
  void cancel_and_wait() {
    cancel();
    (void)wait();
  }

  // Cancels any running utterance and releases the output session if held warm.
  void release_audio() {
    cancel_and_wait();
    output_.teardown();
  }

  // Speaks synchronously on this handle, reusing the warm output session if enabled (and keeping
  // it warm afterward when keep_warm is true).
  EspResult<> speak_blocking(const char* text,
                             uint8_t volume_pct = halpp::config::Audio::DEFAULT_VOLUME) {
    cancel_and_wait();
    return speak_on_handle(text, volume_pct, nullptr);
  }

  bool is_running() const {
    return done_sem_ != nullptr && uxSemaphoreGetCount(done_sem_) == 0;
  }

 private:
  template <typename T>
  friend EspResult<> speak_async(BasicSpeechHandle<T>& handle, const char* text,
                                 uint8_t volume_pct);

  struct SinkCtx {
    SpeechOutput<Output>* output = nullptr;
    const std::atomic<bool>* cancel_flag = nullptr;
  };

  static int pcm_sink(const int16_t* samples, size_t count, void* user) {
    auto* ctx = static_cast<SinkCtx*>(user);
    return ctx->output->write_pcm(samples, count, ctx->cancel_flag);
  }

  static void worker_entry(void* arg) {
    auto* self = static_cast<BasicSpeechHandle*>(arg);
    SemaphoreHandle_t sem = self->done_sem_;
    self->result_ =
        self->speak_on_handle(self->text_, self->volume_pct_, &self->cancel_requested_).error();
    detail::tts_finish_async_task(sem);
  }

  EspResult<> speak_on_handle(const char* text, uint8_t volume_pct,
                              const std::atomic<bool>* cancel_flag) {
    if (!text || !*text) return ESP_ERR_INVALID_ARG;
    auto cancelled = [&]() {
      return cancel_flag && cancel_flag->load(std::memory_order_acquire);
    };
    if (cancelled()) return ESP_ERR_NOT_FINISHED;

    // Keep CPU at max freq and disable light sleep while synthesizing & streaming audio.
    ScopedPmLock pm_cpu(PmLock::CpuFreqMax);
    ScopedPmLock pm_no_ls(PmLock::NoLightSleep);

    struct AudioCleanup {
      SpeechOutput<Output>* output;
      bool keep;
      ~AudioCleanup() {
        if (!keep) output->teardown();
      }
    } cleanup{&output_, keep_warm_};

    if (EspError err =
            output_.ensure_ready(volume_pct, detail::tts_sample_rate_hz(), cancel_flag)) {
      return err;
    }

    SinkCtx ctx{.output = &output_, .cancel_flag = cancel_flag};
    EspResult<> synth_res = detail::tts_synthesize_pcm(text, &pcm_sink, &ctx, volume_pct,
                                                       cancel_flag != nullptr);

    if (synth_res && !cancelled()) {
      output_.flush_tail(cancel_flag);
    }
    return synth_res;
  }

  SpeechOutput<Output> output_;
  bool keep_warm_ = false;

  std::atomic<bool> cancel_requested_{false};
  SemaphoreHandle_t done_sem_ = nullptr;
  esp_err_t result_ = ESP_OK;
  uint8_t volume_pct_ = halpp::config::Audio::DEFAULT_VOLUME;
  char text_[128] = {};
};

template <typename Output>
BasicSpeechHandle(Output&) -> BasicSpeechHandle<detail::NormalizedSpeechOutput<Output>>;

using SpeechHandle = BasicSpeechHandle<Speaker>;
using MixerSpeechHandle = BasicSpeechHandle<Mixer>;

// Synthesizes and streams the English utterance via sanoTTS to `output` synchronously.
template <typename Output>
EspResult<> speak_blocking(Output& output, const char* text,
                           uint8_t volume_pct = halpp::config::Audio::DEFAULT_VOLUME) {
  BasicSpeechHandle<detail::NormalizedSpeechOutput<Output>> temp(output);
  return temp.speak_blocking(text, volume_pct);
}

// Starts speaking the utterance asynchronously on `handle`. If `handle` already has an utterance
// running, it is cancelled and joined before starting the new utterance.
template <typename Output>
EspResult<> speak_async(BasicSpeechHandle<Output>& handle, const char* text,
                        uint8_t volume_pct = halpp::config::Audio::DEFAULT_VOLUME) {
  if (!text || !*text) return ESP_ERR_INVALID_ARG;

  handle.cancel_and_wait();

  handle.done_sem_ = xSemaphoreCreateBinary();
  if (!handle.done_sem_) return ESP_ERR_NO_MEM;

  const size_t len = std::min(std::strlen(text), sizeof(handle.text_) - 1);
  std::memcpy(handle.text_, text, len);
  handle.text_[len] = '\0';
  handle.volume_pct_ = volume_pct;
  handle.result_ = ESP_OK;
  handle.cancel_requested_.store(false, std::memory_order_release);

  if (!detail::tts_start_async_task(&BasicSpeechHandle<Output>::worker_entry, &handle)) {
    vSemaphoreDelete(handle.done_sem_);
    handle.done_sem_ = nullptr;
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

}  // namespace halpp::audio

namespace halpp {
using audio::BasicSpeechHandle;
using audio::MixerSpeechHandle;
using audio::speak_async;
using audio::speak_blocking;
using audio::SpeechHandle;
using audio::SpeechOutput;
}  // namespace halpp
