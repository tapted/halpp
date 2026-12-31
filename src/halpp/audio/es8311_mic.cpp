#include "halpp/audio/es8311_mic.hpp"

#include <cinttypes>
#include <esp_log.h>

namespace halpp {

namespace {
constexpr const char TAG[] = "Es8311Mic";
}  // namespace

EspResult<> Es8311Mic::on_set_hardware_gain(float gain_db) {
  return codec().set_mic_gain(gain_db);
}

EspResult<> Es8311Mic::on_set_hardware_volume(int8_t volume_db) {
  return codec().set_mic_volume(volume_db);
}

EspResult<> Es8311Mic::init_default(uint8_t i2c_address) {
  Es8311& c = codec();
  if (!rx_active_) {
    if (EspError err = c.retain_codec(i2c_address, config_.sample_rate, config_.bits_per_sample)) {
      return err;
    }
    rx_active_ = true;
  }

  if (EspError err = c.configure_microphone(false /* analog mic */)) return err;
  if (EspError err = c.set_microphone_fade(Es8311Fade::Fade64LRCK)) return err;
  if (EspError err = c.set_mic_gain(config_.default_gain_db)) return err;
  if (EspError err = c.set_mic_volume(config_.default_volume_db)) return err;
  if (EspError err = c.set_mic_mute(false)) return err;

  gain_db_ = config_.default_gain_db;
  volume_db_ = config_.default_volume_db;
  ESP_LOGI(TAG, "ES8311 mic initialized (rate=%" PRIu32 " Hz, gain=%.1f dB, vol=%d dB)",
           config_.sample_rate, static_cast<double>(gain_db_), static_cast<int>(volume_db_));
  return ESP_OK;
}

EspResult<> Es8311Mic::reset() {
  if (!rx_active_) return ESP_OK;
  rx_active_ = false;
  Es8311& c = codec();
  if (c.i2c_dev_) {
    (void)c.set_mic_mute(true);
  }
  return c.release_codec(false /* for_powerdown */);
}

EspResult<> Es8311Mic::powerdown() {
  if (!rx_active_) return ESP_OK;
  rx_active_ = false;
  Es8311& c = codec();
  if (c.codec_users_ > 1 && c.i2c_dev_) {
    (void)c.set_mic_mute(true);
  }
  return c.release_codec(true /* for_powerdown */);
}

}  // namespace halpp
