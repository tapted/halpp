#pragma once

#include "halpp/audio/microphone.hpp"

namespace halpp::audio {

/**
 * @brief Generic digital microphone driver for devices without an I2C control plane.
 *
 * Supports both:
 *  - PDM digital microphones (e.g. MSM261D4030H1CPM) when PIN_PDM_CLK / PIN_PDM_DATA are
 *    configured (hardware PDM-to-PCM decimation on PDM_RX_PORT, outputting 16-bit PCM).
 *  - Standard Philips-format I2S microphones (e.g. INMP441, MSM261S4030H0, including
 *    24-bit-in-32-bit layouts via MIC_BITS_PER_SAMPLE / RX_SLOT_BIT_WIDTH) when PIN_DATA_IN
 *    is configured.
 *
 * All I2S/PDM RX lifecycle, DMA draining, and reads are handled by the Microphone base class
 * and I2SMaster.
 */
class GenericMicrophone : public Microphone {
 public:
  constexpr GenericMicrophone() = default;
  explicit GenericMicrophone(Config config) : Microphone(config) {}
  ~GenericMicrophone() override { end_rx(true /* powerdown */); }

 private:
  GenericMicrophone(const GenericMicrophone&) = delete;
  GenericMicrophone& operator=(const GenericMicrophone&) = delete;
};

}  // namespace halpp::audio

namespace halpp {
using audio::GenericMicrophone;
}  // namespace halpp
