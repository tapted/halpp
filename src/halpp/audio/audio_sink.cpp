#include "halpp/audio/audio_sink.hpp"

#include <array>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "halpp/audio/speaker.hpp"
#include "halpp/system/board_power.hpp"

static constexpr char TAG[] = "halpp::audio_sink";

namespace halpp::audio {

uint32_t SpeakerAudioSink::preferred_sample_rate_hz() const {
  return speaker_.config().sample_rate;
}

EspResult<> SpeakerAudioSink::begin(uint32_t sample_rate_hz, uint8_t volume_pct,
                                    CancelToken cancel) {
  const Speaker::Config& cfg = speaker_.config();
  if (cfg.sample_rate != sample_rate_hz || cfg.is_stereo ||
      cfg.bits_per_sample != I2S_DATA_BIT_WIDTH_16BIT) {
    ESP_LOGE(TAG, "Speaker is %u Hz %u-bit %s but stream is %u Hz 16-bit mono; use MixerAudioSink",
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
    volume_pct_ = 0;  // Force volume to be (re)applied after a fresh start.
  }
  if (volume_pct_ != volume_pct) {
    speaker_.set_hardware_volume(volume_pct).log_error(TAG, "set_hardware_volume");
    volume_pct_ = volume_pct;
  }
  return ESP_OK;
}

bool SpeakerAudioSink::write(std::span<const int16_t> pcm, CancelToken cancel) {
  // Short timeouts when interruptible so cancel() is honoured promptly.
  auto written = speaker_.write(pcm.data(), pcm.size_bytes(), cancel.interruptible() ? 200 : 2000);
  if (!written) {
    written.strip().log_error(TAG, "speaker.write failed");
    return false;
  }
  return true;
}

void SpeakerAudioSink::drain(CancelToken cancel) {
  // Push trailing silence through the I2S DMA ring so the final syllable is played out before
  // end_tx() stops the channel.
  static constexpr std::array<int16_t, 512> kSilence{};
  for (int i = 0; i < 6 && !cancel.requested(); ++i) {
    (void)speaker_.write(kSilence.data(), sizeof(kSilence), 200);
  }
}

void SpeakerAudioSink::end() {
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
