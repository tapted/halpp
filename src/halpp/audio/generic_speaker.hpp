#pragma once

#include "halpp/audio/speaker.hpp"

namespace halpp::audio {

/**
 * @brief Generic I2S speaker/DAC driver for devices without an I2C control plane.
 *
 * Covers standard Philips-format I2S DACs and Class-D amps such as PCM5100A, PCM5102,
 * MAX98357A, and UDA1334A. All I2S TX lifecycle, optional amp-enable GPIO, and optional
 * external I2S mux control are handled by the Speaker base class and I2SMaster; volume
 * control is performed in software (e.g. via halpp::audio::Mixer).
 */
class GenericSpeaker : public Speaker {
 public:
  constexpr GenericSpeaker() = default;
  explicit GenericSpeaker(Config config) : Speaker(config) {}
  ~GenericSpeaker() override { end_tx(true /* powerdown */); }

 private:
  GenericSpeaker(const GenericSpeaker&) = delete;
  GenericSpeaker& operator=(const GenericSpeaker&) = delete;
};

}  // namespace halpp::audio

namespace halpp {
using audio::GenericSpeaker;
}  // namespace halpp
