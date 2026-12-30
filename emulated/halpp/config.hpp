#pragma once

#include <cstdint>

namespace halpp::emulated {

struct Defaults {
  struct Display {
    static constexpr uint16_t WIDTH = 360;
    static constexpr uint16_t HEIGHT = 360;
    static constexpr uint8_t BACKLIGHT_DEFAULT = 90;
    static constexpr uint8_t BACKLIGHT_MAX = 100;
  };

  struct Knob {
    static constexpr bool IS_BIDIRECTIONAL_SWITCH = false;
    static constexpr bool ACTIVE_LOW = true;
    static constexpr uint32_t DEBOUNCE_US = 5000;
    static constexpr uint32_t REVERSE_LOCKOUT_US = 20000;
  };

  struct Haptics {
    static constexpr uint8_t I2C_ADDRESS = 0x5A;
    static constexpr bool IS_LRA = false;
  };

  struct Sensors {
    static constexpr uint8_t SHTC3_I2C_ADDRESS = 0x70;
    static constexpr float SHTC3_TEMP_OFFSET_C = 0.0f;
  };

  struct Audio {
    static constexpr uint8_t DEFAULT_VOLUME = 70;
    static constexpr uint32_t SAMPLE_RATE = 16000;
    static constexpr uint32_t MIC_SAMPLE_RATE = 16000;
    static constexpr bool SPEAKER_IS_STEREO = false;
    static constexpr bool MIC_IS_STEREO = true;
    static constexpr uint8_t RX_TDM_SLOTS = 0;
    static constexpr uint16_t RX_TDM_SLOT_MASK = 0;
  };
};

}  // namespace halpp::emulated

#if __has_include("hal/board_emulated.hpp")
#include "hal/board_emulated.hpp"
namespace halpp {
using config = halpp::board::config;
}  // namespace halpp
#else
namespace halpp {
using config = halpp::emulated::Defaults;
}  // namespace halpp
#endif
