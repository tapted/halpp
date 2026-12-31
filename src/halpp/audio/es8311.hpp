#pragma once

#include <cstdint>

#include "espbase/esp_result.hpp"
#include "halpp/audio/speaker.hpp"
#include "halpp/i2c/i2c_device.hpp"

namespace halpp {

enum class Es8311Resolution { Res16 = 16, Res18 = 18, Res20 = 20, Res24 = 24, Res32 = 32 };

enum class Es8311Fade {
  Off = 0,
  Fade4LRCK,  // 4LRCK means ramp 0.25dB/4LRCK
  Fade8LRCK,
  Fade16LRCK,
  Fade32LRCK,
  Fade64LRCK,
  Fade128LRCK,
  Fade256LRCK,
  Fade512LRCK,
  Fade1024LRCK,
  Fade2048LRCK,
  Fade4096LRCK,
  Fade8192LRCK,
  Fade16384LRCK,
  Fade32768LRCK,
  Fade65536LRCK
};

struct Es8311Config {
  bool mclk_inverted = false;
  bool sclk_inverted = false;
  // true: from MCLK pin (pin no. 2), false: from SCLK pin (pin no. 6)
  bool mclk_from_mclk_pin = true;
  uint32_t mclk_frequency = 44100 * 256;  // ignored if MCLK is taken from SCLK pin
  uint32_t sample_frequency = 44100;      // Hz

  Es8311Resolution resolution = Es8311Resolution::Res16;
};

class Es8311Mic;

class Es8311 : public halpp::audio::Speaker {
 public:
  constexpr Es8311() = default;
  ~Es8311() { end_tx(true /* powerdown */); }

  // Speaker (DAC) controls
  EspResult<> set_voice_volume(int percent);
  EspResult<> get_voice_volume(int& percent) const;
  EspResult<> set_voice_mute(bool mute);
  EspResult<> set_voice_fade(Es8311Fade fade);

  // Microphone (ADC) controls
  EspResult<> set_microphone_fade(Es8311Fade fade);
  // Total analog + ADC scale gain in dB (0..72 dB):
  //   0..30 dB -> REG14 analog PGA (3 dB steps)
  //   30..72 dB -> 30 dB analog PGA + REG16 ADC_SCALE (0..42 dB in 6 dB steps)
  EspResult<> set_mic_gain(float gain_db);
  // Digital ADC volume in dB (-95..+32 dB, 0.5 dB/step; 0 dB = 0xBF)
  EspResult<> set_mic_volume(int8_t volume_db);
  EspResult<> set_mic_mute(bool mute);

  EspResult<> configure_microphone(bool digital_mic);
  EspResult<> configure_alc(bool enable);

 private:
  friend class Es8311Mic;

  I2CDevice i2c_dev_;
  uint8_t codec_users_ = 0;
  bool tx_active_ = false;

  EspResult<> write_reg(uint8_t reg_addr, uint8_t data);
  EspResult<> read_reg(uint8_t reg_addr, uint8_t& data);

  EspResult<> config_clock(const Es8311Config& config);
  EspResult<> config_format(Es8311Resolution res);
  EspResult<> config_sample_frequency(uint32_t mclk, uint32_t sample_rate);

  // Takes ownership of a configured I2CDevice and initializes the codec
  EspResult<> start(I2CDevice i2c_dev, const Es8311Config& config);
  EspResult<> powerdown_hardware();

  // Reference-counted codec lifecycle shared between Speaker (TX) and Es8311Mic (RX)
  EspResult<> retain_codec(uint8_t i2c_address, uint32_t sample_rate,
                           i2s_data_bit_width_t bits_per_sample);
  EspResult<> release_codec(bool for_powerdown);

  virtual EspResult<> on_set_hardware_volume(uint8_t percent) override;
  virtual EspResult<> init_default(uint8_t i2c_address) override;
  virtual EspResult<> reset() override;
  // Powerdown, before a deep sleep.
  // Always follow: Disable Amp -> Es8311::powerdown() -> Disable I2S -> Deinit I2C.
  virtual EspResult<> powerdown() override;

  Es8311(const Es8311&) = delete;
  Es8311& operator=(const Es8311&) = delete;
};

}  // namespace halpp