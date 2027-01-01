#include "halpp/audio/tts.hpp"

#include <algorithm>
#include <cstring>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <type_traits>

#include "espbase/pm_lock.hpp"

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
  AudioSink* sink;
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
    AudioSink& sink;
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
  SpeakerAudioSink sink{speaker};
  return SpeechHandle{sink}.speak_blocking(text, volume_pct);
}

}  // namespace halpp::audio
