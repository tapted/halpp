#pragma once

#include "espbase/esp_result.hpp"
#include "halpp/config.hpp"

struct i2s_channel_obj_t;
typedef struct i2s_channel_obj_t* i2s_chan_handle_t;

namespace halpp::audio {

class Speaker {
 public:
  virtual ~Speaker() = default;

  struct Config {
    uint32_t sample_rate = halpp::config::Audio::SAMPLE_RATE;
    i2s_data_bit_width_t bits_per_sample = halpp::config::Audio::BITS_PER_SAMPLE;
    uint8_t default_volume = halpp::config::Audio::DEFAULT_VOLUME;
    gpio_num_t amp_enable_pin = halpp::config::Audio::PIN_AMP_ENABLE;
    gpio_num_t i2s_mux_pin = halpp::config::Audio::PIN_I2S_MUX;
    bool is_stereo = halpp::config::Audio::SPEAKER_IS_STEREO;
  };

  const Config& config() const { return config_; }

  bool is_running() const { return tx_chan_ != nullptr; }
  i2s_chan_handle_t get_tx_handle() const { return tx_chan_; }

  // Initializes the I2C codec, I2S DMA, and powers on the Amp
  EspResult<> start_tx();

  // Powers down the Amp, resets() (or powerdown()s) the device, then releases the i2s channel.
  EspResult<> end_tx(bool powerdown = false);

  EspResult<> set_amp_enable(bool enable);
  EspResult<> set_hardware_volume(uint8_t percent);
  uint8_t get_hardware_volume() const { return volume_; }

  EspResult<size_t> write(const void* samples, size_t count, uint32_t timeout_ms = 1000);

 protected:
  Config config_;
  uint8_t volume_ = 0;
  i2s_chan_handle_t tx_chan_ = nullptr;

  constexpr Speaker() = default;
  explicit Speaker(Config config) : config_(config) {}

  // Default no-op hooks for stateless I2S DACs/amps without an I2C control plane
  virtual EspResult<> on_set_hardware_volume(uint8_t /*percent*/) { return ESP_OK; }
  virtual EspResult<> init_default(uint8_t /*i2c_address*/) { return ESP_OK; }
  virtual EspResult<> reset() { return ESP_OK; }
  virtual EspResult<> powerdown() { return ESP_OK; }

  Speaker(const Speaker&) = delete;
  Speaker& operator=(const Speaker&) = delete;
  Speaker(Speaker&&) = delete;
  Speaker& operator=(Speaker&&) = delete;
};

}  // namespace halpp::audio