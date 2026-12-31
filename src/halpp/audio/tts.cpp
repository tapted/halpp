#include "halpp/audio/tts.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <type_traits>

#include "espbase/pm_lock.hpp"
#include "halpp/audio/speaker.hpp"
#include "halpp/system/board_power.hpp"

#if __has_include(<sanotts.hpp>)
#include <sanotts.hpp>
#define HALPP_HAS_SANOTTS 1
#else
#define HALPP_HAS_SANOTTS 0
#endif

static constexpr char TAG[] = "halpp::tts";

static_assert(std::is_same_v<SemaphoreHandle_t, QueueDefinition*>,
              "tts.hpp forward-declares SemaphoreHandle_t as QueueDefinition*");

namespace halpp::audio {
namespace {

constexpr uint32_t kAsyncTaskStackBytes = 4096;
constexpr UBaseType_t kAsyncTaskPriority = 3;

uint32_t synth_sample_rate_hz() {
#if HALPP_HAS_SANOTTS
  return sanotts::kSampleRateHz;
#else
  return halpp::config::Audio::SAMPLE_RATE;
#endif
}

struct SinkCtx {
  SpeechSink* sink;
  CancelToken cancel;
};

#if HALPP_HAS_SANOTTS
// sanoTTS PCM callback: returns non-zero to abort synthesis.
int pcm_trampoline(const int16_t* samples, size_t count, void* user) {
  auto* ctx = static_cast<SinkCtx*>(user);
  if (!samples || count == 0) return 0;
  if (ctx->cancel.requested()) return 1;
  if (!ctx->sink->write({samples, count}, ctx->cancel)) return 1;
  return ctx->cancel.requested() ? 1 : 0;
}
#endif

EspResult<> synthesize(const char* text, SinkCtx& ctx, uint8_t volume_pct) {
#if !HALPP_HAS_SANOTTS
  (void)text;
  (void)ctx;
  (void)volume_pct;
  return EspError(ESP_ERR_NOT_SUPPORTED).log(TAG, "sanotts component is not available");
#else
  ESP_LOGI(TAG, "Speaking%s: \"%s\" (vol=%u%%, int_sram free=%u largest=%u B)",
           ctx.cancel.interruptible() ? " (async)" : "", text, static_cast<unsigned>(volume_pct),
           static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
           static_cast<unsigned>(
               heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
  return sanotts::synthesize_blocking(text, &pcm_trampoline, &ctx);
#endif
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// SpeechHandle

SpeechHandle::~SpeechHandle() { release_audio(); }

EspResult<> SpeechHandle::speak_blocking(const char* text, uint8_t volume_pct) {
  cancel_and_wait();
  return speak(text, volume_pct, CancelToken{});
}

EspResult<> SpeechHandle::speak_async(const char* text, uint8_t volume_pct) {
  if (!text || !*text) return ESP_ERR_INVALID_ARG;

  cancel_and_wait();

  done_sem_ = xSemaphoreCreateBinary();
  if (!done_sem_) return ESP_ERR_NO_MEM;

  const size_t text_len = std::strlen(text);
  if (text_len > kMaxAsyncTextLen) {
    ESP_LOGW(TAG, "Truncating %u-char utterance to %u chars", static_cast<unsigned>(text_len),
             static_cast<unsigned>(kMaxAsyncTextLen));
  }
  const size_t len = std::min(text_len, kMaxAsyncTextLen);
  std::memcpy(text_, text, len);
  text_[len] = '\0';
  volume_pct_ = volume_pct;
  result_ = ESP_OK;
  cancel_requested_.store(false, std::memory_order_release);

  if (xTaskCreate(&worker_entry, "tts_async", kAsyncTaskStackBytes, this, kAsyncTaskPriority,
                  nullptr) != pdPASS) {
    vSemaphoreDelete(done_sem_);
    done_sem_ = nullptr;
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

EspResult<> SpeechHandle::wait() {
  if (done_sem_) {
    xSemaphoreTake(done_sem_, portMAX_DELAY);
    vSemaphoreDelete(done_sem_);
    done_sem_ = nullptr;
  }
  return result_;
}

void SpeechHandle::release_audio() {
  cancel_and_wait();
  sink_.end();
}

void SpeechHandle::set_keep_warm(bool enable) {
  if (keep_warm_ == enable) return;
  cancel_and_wait();
  keep_warm_ = enable;
  if (!keep_warm_) sink_.end();
}

bool SpeechHandle::is_running() const {
  return done_sem_ != nullptr && uxSemaphoreGetCount(done_sem_) == 0;
}

void SpeechHandle::worker_entry(void* arg) {
  auto* self = static_cast<SpeechHandle*>(arg);
  // `self` may be destroyed as soon as the semaphore is given, so copy it out first.
  SemaphoreHandle_t done_sem = self->done_sem_;
  self->result_ =
      self->speak(self->text_, self->volume_pct_, CancelToken{self->cancel_requested_}).error();
  xSemaphoreGive(done_sem);
  vTaskDelete(nullptr);
}

EspResult<> SpeechHandle::speak(const char* text, uint8_t volume_pct, CancelToken cancel) {
  if (!text || !*text) return ESP_ERR_INVALID_ARG;
  if (cancel.requested()) return ESP_ERR_NOT_FINISHED;

  // Keep CPU at max freq and disable light sleep while synthesizing & streaming audio.
  ScopedPmLock pm_cpu(PmLock::CpuFreqMax);
  ScopedPmLock pm_no_ls(PmLock::NoLightSleep);

  struct EndSession {
    SpeechSink& sink;
    bool keep_warm;
    ~EndSession() {
      if (!keep_warm) sink.end();
    }
  } end_session{sink_, keep_warm_};

  if (EspError err = sink_.begin(synth_sample_rate_hz(), volume_pct, cancel)) return err;

  SinkCtx ctx{.sink = &sink_, .cancel = cancel};
  EspResult<> res = synthesize(text, ctx, volume_pct);
  if (res && !cancel.requested()) sink_.drain(cancel);
  return res;
}

EspResult<> speak_blocking(Speaker& speaker, const char* text, uint8_t volume_pct) {
  SpeakerSpeechSink sink{speaker};
  return SpeechHandle{sink}.speak_blocking(text, volume_pct);
}

// ---------------------------------------------------------------------------------------------
// SpeakerSpeechSink

EspResult<> SpeakerSpeechSink::begin(uint32_t sample_rate_hz, uint8_t volume_pct,
                                     CancelToken cancel) {
  const Speaker::Config& cfg = speaker_.config();
  if (cfg.sample_rate != sample_rate_hz || cfg.is_stereo ||
      cfg.bits_per_sample != I2S_DATA_BIT_WIDTH_16BIT) {
    ESP_LOGE(TAG, "Speaker is %u Hz %u-bit %s but speech is %u Hz 16-bit mono; use MixerSpeechSink",
             static_cast<unsigned>(cfg.sample_rate), static_cast<unsigned>(cfg.bits_per_sample),
             cfg.is_stereo ? "stereo" : "mono", static_cast<unsigned>(sample_rate_hz));
    return ESP_ERR_NOT_SUPPORTED;
  }
  if (cancel.requested()) return ESP_ERR_NOT_FINISHED;

  // Only own the audio rail and TX if nobody else (e.g. a Mixer) already has the Speaker running.
  if (!speaker_.is_running()) {
    if constexpr (halpp::config::Power::PIN_AUDIO_POWER != GPIO_NUM_NC) {
      if (!audio_powered_) {
        halpp::BoardPower::set_audio_power(true);
        audio_powered_ = true;
        vTaskDelay(pdMS_TO_TICKS(25) + 1);
      }
      if (cancel.requested()) {
        end();
        return ESP_ERR_NOT_FINISHED;
      }
    }
    if (EspError err = speaker_.start_tx()) {
      end();
      return err.log(TAG, "Speaker start_tx failed");
    }
    started_tx_ = true;
    volume_pct_ = 0;  // Force the volume to be (re)applied after a fresh start.
  }
  if (volume_pct_ != volume_pct) {
    speaker_.set_hardware_volume(volume_pct).log_error(TAG, "set_hardware_volume");
    volume_pct_ = volume_pct;
  }
  return ESP_OK;
}

bool SpeakerSpeechSink::write(std::span<const int16_t> pcm, CancelToken cancel) {
  // Short timeouts when interruptible so cancel() is honoured promptly.
  auto written = speaker_.write(pcm.data(), pcm.size_bytes(), cancel.interruptible() ? 200 : 2000);
  if (!written) {
    written.strip().log_error(TAG, "speaker.write failed");
    return false;
  }
  return true;
}

void SpeakerSpeechSink::drain(CancelToken cancel) {
  // Push trailing silence through the I2S DMA ring so the final syllable is played out before
  // end_tx() stops the channel.
  static constexpr std::array<int16_t, 512> kSilence{};
  for (int i = 0; i < 6 && !cancel.requested(); ++i) {
    (void)speaker_.write(kSilence.data(), sizeof(kSilence), 200);
  }
}

void SpeakerSpeechSink::end() {
  if (started_tx_) {
    if (speaker_.is_running()) {
      speaker_.end_tx(true).log_error(TAG, "Speaker end_tx(powerdown) failed");
    }
    started_tx_ = false;
  }
  if (audio_powered_) {
    halpp::BoardPower::set_audio_power(false);
    audio_powered_ = false;
  }
  volume_pct_ = 0;
}

}  // namespace halpp::audio
