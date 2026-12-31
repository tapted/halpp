#include "halpp/audio/tts.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "espbase/pm_lock.hpp"
#include "halpp/system/board_power.hpp"

#if __has_include(<sanotts.hpp>)
#include <sanotts.hpp>
#define HALPP_HAS_SANOTTS 1
#else
#define HALPP_HAS_SANOTTS 0
#endif

static constexpr char TAG[] = "halpp::tts";

namespace halpp::audio {
namespace {

constexpr uint32_t kAsyncTaskStackBytes = 4096;

struct SinkCtx {
  Speaker* speaker = nullptr;
  const std::atomic<bool>* cancel_flag = nullptr;

  bool cancelled() const {
    return cancel_flag && cancel_flag->load(std::memory_order_acquire);
  }
};

#if HALPP_HAS_SANOTTS
int speaker_pcm_sink(const int16_t* samples, size_t count, void* user) {
  auto* ctx = static_cast<SinkCtx*>(user);
  if (!ctx || !ctx->speaker || !samples || count == 0) return 0;
  if (ctx->cancelled()) return 1;

  const size_t bytes = count * sizeof(int16_t);
  auto written = ctx->speaker->write(samples, bytes, ctx->cancel_flag ? 200 : 2000);
  if (!written) {
    written.strip().log_error(TAG, "speaker.write failed");
    return 1;
  }
  return ctx->cancelled() ? 1 : 0;
}

void flush_trailing_silence(Speaker& speaker, const std::atomic<bool>* cancel_flag) {
  auto cancelled = [&]() {
    return cancel_flag && cancel_flag->load(std::memory_order_acquire);
  };
  std::array<int16_t, 512> silence{};
  for (int i = 0; i < 6 && !cancelled(); ++i) {
    (void)speaker.write(silence.data(), silence.size() * sizeof(int16_t), 200);
  }
}
#endif

}  // namespace

void SpeechHandle::set_keep_warm(bool enable) {
  if (keep_warm_ == enable) return;
  cancel_and_wait();
  keep_warm_ = enable;
  if (!keep_warm_) {
    teardown_audio();
  }
}

bool SpeechHandle::is_running() const {
  return done_sem_ != nullptr && uxSemaphoreGetCount(done_sem_) == 0;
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
  teardown_audio();
}

void SpeechHandle::teardown_audio() {
  if (speaker_ && speaker_->is_running()) {
    speaker_->end_tx(true).log_error(TAG, "Speaker end_tx(powerdown) failed");
  }
  if (audio_powered_) {
    halpp::BoardPower::set_audio_power(false);
    audio_powered_ = false;
  }
  last_volume_pct_ = 0;
}

EspResult<> SpeechHandle::ensure_audio_ready(uint8_t volume_pct,
                                             const std::atomic<bool>* cancel_flag) {
  if (!speaker_) return ESP_ERR_INVALID_STATE;
  auto cancelled = [&]() {
    return cancel_flag && cancel_flag->load(std::memory_order_acquire);
  };
  if (cancelled()) return ESP_ERR_NOT_FINISHED;

  if constexpr (halpp::config::Power::PIN_AUDIO_POWER != GPIO_NUM_NC) {
    if (!audio_powered_) {
      halpp::BoardPower::set_audio_power(true);
      audio_powered_ = true;
      vTaskDelay(pdMS_TO_TICKS(25) + 1);
    }
    if (cancelled()) return ESP_ERR_NOT_FINISHED;
  }

  if (!speaker_->is_running()) {
    if (EspError err = speaker_->start_tx()) {
      teardown_audio();
      return err.log(TAG, "Speaker start_tx failed");
    }
    speaker_->set_hardware_volume(volume_pct).log_error(TAG, "set_hardware_volume");
    last_volume_pct_ = volume_pct;
  } else if (last_volume_pct_ != volume_pct) {
    speaker_->set_hardware_volume(volume_pct).log_error(TAG, "set_hardware_volume");
    last_volume_pct_ = volume_pct;
  }
  return ESP_OK;
}

EspResult<> SpeechHandle::speak_on_handle(const char* text, uint8_t volume_pct,
                                          const std::atomic<bool>* cancel_flag) {
  if (!text || !*text) return ESP_ERR_INVALID_ARG;
  if (!speaker_) return ESP_ERR_INVALID_STATE;
#if !HALPP_HAS_SANOTTS
  (void)volume_pct;
  (void)cancel_flag;
  return EspError(ESP_ERR_NOT_SUPPORTED).log(TAG, "sanotts component is not available");
#else
  auto cancelled = [&]() {
    return cancel_flag && cancel_flag->load(std::memory_order_acquire);
  };
  if (cancelled()) return ESP_ERR_NOT_FINISHED;

  // Keep CPU at max freq and disable light sleep while synthesizing & streaming I2S DMA.
  ScopedPmLock pm_cpu(PmLock::CpuFreqMax);
  ScopedPmLock pm_no_ls(PmLock::NoLightSleep);

  struct AudioCleanup {
    SpeechHandle* self;
    bool keep;
    ~AudioCleanup() {
      if (!keep) self->teardown_audio();
    }
  } cleanup{this, keep_warm_};

  if (EspError err = ensure_audio_ready(volume_pct, cancel_flag)) {
    return err;
  }

  ESP_LOGI(TAG, "Speaking%s: \"%s\" (vol=%u%%)", cancel_flag ? " (async)" : "", text,
           static_cast<unsigned>(volume_pct));
  SinkCtx ctx{.speaker = speaker_, .cancel_flag = cancel_flag};
  esp_err_t synth_err = sanotts::synthesize_blocking(text, &speaker_pcm_sink, &ctx);

  // Flush ~120 ms of trailing silence so I2S DMA plays the final syllable cleanly.
  if (synth_err == ESP_OK && !cancelled()) {
    flush_trailing_silence(*speaker_, cancel_flag);
  }
  return synth_err;
#endif
}

EspResult<> SpeechHandle::speak_blocking(const char* text, uint8_t volume_pct) {
  cancel_and_wait();
  return speak_on_handle(text, volume_pct, nullptr);
}

void SpeechHandle::worker_entry(void* arg) {
  auto* self = static_cast<SpeechHandle*>(arg);
  SemaphoreHandle_t sem = self->done_sem_;
  self->result_ =
      self->speak_on_handle(self->text_, self->volume_pct_, &self->cancel_requested_).error();
  xSemaphoreGive(sem);
  vTaskDelete(nullptr);
}

EspResult<> speak_blocking(Speaker& speaker, const char* text, uint8_t volume_pct) {
  SpeechHandle temp(speaker);
  return temp.speak_blocking(text, volume_pct);
}

EspResult<> speak_async(SpeechHandle& handle, const char* text, uint8_t volume_pct) {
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

  BaseType_t ok = xTaskCreate(&SpeechHandle::worker_entry, "tts_async", kAsyncTaskStackBytes,
                              &handle, 3, nullptr);
  if (ok != pdPASS) {
    vSemaphoreDelete(handle.done_sem_);
    handle.done_sem_ = nullptr;
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

}  // namespace halpp::audio
