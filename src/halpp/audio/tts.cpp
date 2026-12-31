#include "halpp/audio/tts.hpp"

#include <array>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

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

}  // namespace

namespace detail {

uint32_t tts_sample_rate_hz() {
#if HALPP_HAS_SANOTTS
  return sanotts::kSampleRateHz;
#else
  return halpp::config::Audio::SAMPLE_RATE;
#endif
}

void tts_delay_ms(uint32_t ms) {
  if (ms > 0) {
    vTaskDelay(pdMS_TO_TICKS(ms) + 1);
  }
}

bool tts_start_async_task(void (*entry)(void*), void* arg) {
  return xTaskCreate(entry, "tts_async", kAsyncTaskStackBytes, arg, 3, nullptr) == pdPASS;
}

[[noreturn]] void tts_finish_async_task(SemaphoreHandle_t done_sem) {
  xSemaphoreGive(done_sem);
  vTaskDelete(nullptr);
  for (;;) {
  }
}

EspResult<> tts_synthesize_pcm(const char* text, PcmSinkFn sink, void* user, uint8_t volume_pct,
                               bool is_async) {
#if !HALPP_HAS_SANOTTS
  (void)text;
  (void)sink;
  (void)user;
  (void)volume_pct;
  (void)is_async;
  return EspError(ESP_ERR_NOT_SUPPORTED).log(TAG, "sanotts component is not available");
#else
  const size_t int_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  const size_t int_largest =
      heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  ESP_LOGI(TAG, "Speaking%s: \"%s\" (vol=%u%%, int_sram free=%u largest=%u B)",
           is_async ? " (async)" : "", text, static_cast<unsigned>(volume_pct),
           static_cast<unsigned>(int_free), static_cast<unsigned>(int_largest));
  return sanotts::synthesize_blocking(text, sink, user);
#endif
}

}  // namespace detail

EspResult<> SpeechOutput<Speaker>::ensure_ready(uint8_t volume_pct, uint32_t /*sample_rate_hz*/,
                                                const std::atomic<bool>* cancel_flag) {
  if (!speaker_) return ESP_ERR_INVALID_STATE;
  auto cancelled = [&]() { return cancel_flag && cancel_flag->load(std::memory_order_acquire); };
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
      teardown();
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

int SpeechOutput<Speaker>::write_pcm(const int16_t* samples, size_t count,
                                     const std::atomic<bool>* cancel_flag) {
  if (!speaker_ || !samples || count == 0) return 0;
  auto cancelled = [&]() { return cancel_flag && cancel_flag->load(std::memory_order_acquire); };
  if (cancelled()) return 1;

  const size_t bytes = count * sizeof(int16_t);
  auto written = speaker_->write(samples, bytes, cancel_flag ? 200 : 2000);
  if (!written) {
    written.strip().log_error(TAG, "speaker.write failed");
    return 1;
  }
  return cancelled() ? 1 : 0;
}

void SpeechOutput<Speaker>::flush_tail(const std::atomic<bool>* cancel_flag) {
  if (!speaker_) return;
  auto cancelled = [&]() { return cancel_flag && cancel_flag->load(std::memory_order_acquire); };
  // Flush ~120 ms of trailing silence so I2S DMA plays the final syllable cleanly.
  std::array<int16_t, 512> silence{};
  for (int i = 0; i < 6 && !cancelled(); ++i) {
    (void)speaker_->write(silence.data(), silence.size() * sizeof(int16_t), 200);
  }
}

void SpeechOutput<Speaker>::teardown() {
  if (speaker_ && speaker_->is_running()) {
    speaker_->end_tx(true).log_error(TAG, "Speaker end_tx(powerdown) failed");
  }
  if (audio_powered_) {
    halpp::BoardPower::set_audio_power(false);
    audio_powered_ = false;
  }
  last_volume_pct_ = 0;
}

}  // namespace halpp::audio
