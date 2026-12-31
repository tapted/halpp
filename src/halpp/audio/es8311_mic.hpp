#pragma once

#include "espbase/esp_result.hpp"
#include "halpp/audio/es8311.hpp"
#include "halpp/audio/microphone.hpp"

namespace halpp {

// halpp::audio::Microphone driver for the ES8311 codec's onboard ADC (analog MIC1P/MIC1N or DMIC).
// Can be used standalone (owns an internal Es8311 codec handle) or paired with an existing Es8311
// Speaker instance so full-duplex / alternating TX+RX share a single I2C device and refcount.
// Kept in its own translation unit so speaker-only projects using Es8311 do not need to link
// halpp/audio/microphone.cpp.
class Es8311Mic : public halpp::audio::Microphone {
 public:
  constexpr Es8311Mic() = default;
  explicit Es8311Mic(Config cfg) : Microphone(cfg) {}
  explicit constexpr Es8311Mic(Es8311& shared_codec) : shared_codec_(&shared_codec) {}
  Es8311Mic(Es8311& shared_codec, Config cfg) : Microphone(cfg), shared_codec_(&shared_codec) {}
  ~Es8311Mic() { end_rx(true /* powerdown */); }

  Es8311& codec() { return shared_codec_ ? *shared_codec_ : owned_codec_; }
  const Es8311& codec() const { return shared_codec_ ? *shared_codec_ : owned_codec_; }

 private:
  Es8311 owned_codec_{};
  Es8311* shared_codec_ = nullptr;
  bool rx_active_ = false;

  virtual EspResult<> on_set_hardware_gain(float gain_db) override;
  virtual EspResult<> on_set_hardware_volume(int8_t volume_db) override;
  virtual EspResult<> init_default(uint8_t i2c_address) override;
  virtual EspResult<> reset() override;
  virtual EspResult<> powerdown() override;

  Es8311Mic(const Es8311Mic&) = delete;
  Es8311Mic& operator=(const Es8311Mic&) = delete;
};

}  // namespace halpp
