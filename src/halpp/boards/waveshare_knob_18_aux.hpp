#pragma once

/**
 * @file waveshare_knob_18_aux.hpp
 * @brief Board configuration preset for Waveshare ESP32-S3-Knob-Touch-LCD-1.8 (auxiliary ESP32-U4WDH).
 *
 * Wiki: https://www.waveshare.com/wiki/ESP32-S3-Knob-Touch-LCD-1.8
 * Notes: See waveshare_knob_18.md in this directory for dual-MCU architecture details.
 *
 * Target: CONFIG_IDF_TARGET_ESP32 (ESP32-U4WDH, 4MB embedded flash, Classic Bluetooth A2DP/HFP).
 * Use this preset as your normal `halpp::board::config` in the auxiliary ESP32 firmware build
 * (or switch on CONFIG_IDF_TARGET_ESP32S3 vs CONFIG_IDF_TARGET_ESP32 in a shared hal/board.hpp)
 * so all halpp drivers read the auxiliary chip's pins automatically through `halpp::config`.
 *
 * Connected peripherals on the ESP32-U4WDH (U14):
 *   - TI PCM5100A stereo I2S DAC (via U18 CH445P mux S1*, active when S3 GPIO 0 is LOW)
 *   - PCM5100A XSMT soft-mute control on GPIO 32 (active-LOW mute; drive HIGH to unmute!)
 *   - Second Alps Alpine SSCM110100 bidirectional rotary switch (SW1: EC2_A=19, EC2_B=22)
 *   - Inter-MCU UART link to the primary ESP32-S3R8 (TX=23 -> S3 RX 48, RX=18 <- S3 TX 38)
 *   - USB-UART bridge (U10, auto-reset EN/IO0) on UART0 (TX=1, RX=3)
 */

#include "halpp/config_defaults.hpp"

namespace halpp::boards {

struct WaveshareKnob18Aux : detail::Defaults {
  struct System : detail::Defaults::System {
    // Boot strapping pin (external 10K pull-up R50; auto-flash DTR# from U10 via 5.1K R14)
    static constexpr gpio_num_t PIN_BOOT = GPIO_NUM_0;
  };

  // ==========================================================================
  // USB-UART Bridge (U10 -> UART0, with auto-reset EN & IO0)
  // ==========================================================================
  struct Usb : detail::Defaults::Usb {
    static constexpr gpio_num_t PIN_UART_TX = GPIO_NUM_1;  // U0TXD -> R65 (470R) -> U10 RXD
    static constexpr gpio_num_t PIN_UART_RX = GPIO_NUM_3;  // U0RXD <- U10 TXD
  };

  // ==========================================================================
  // Inter-MCU UART Link to Primary ESP32-S3R8
  // Schematic net names are from the S3's perspective:
  //   - ESP32_IO23 connects to net ESP32S3_RX (S3 GPIO 48) -> Aux TX
  //   - ESP32_IO18 connects to net ESP32S3_TX (S3 GPIO 38) -> Aux RX
  // ==========================================================================
  struct PeerUart {
    static constexpr gpio_num_t PIN_TX = GPIO_NUM_23;  // -> ESP32S3_RX (S3 GPIO 48)
    static constexpr gpio_num_t PIN_RX = GPIO_NUM_18;  // <- ESP32S3_TX (S3 GPIO 38)
  };

  // ==========================================================================
  // Second Rotary Switch — Alps Alpine SSCM110100 Bidirectional Switch (SW1)
  // Mechanically coupled to the same knob as SW2 (S3), giving both MCUs
  // independent CW/CCW pulses (external 10K pull-ups R55, R56).
  // ==========================================================================
  struct Knob : detail::Defaults::Knob {
    static constexpr gpio_num_t PIN_A = GPIO_NUM_19;  // EC2_A (active-low pulse)
    static constexpr gpio_num_t PIN_B = GPIO_NUM_22;  // EC2_B (active-low pulse)
    static constexpr bool IS_BIDIRECTIONAL_SWITCH = true;
  };

  // ==========================================================================
  // Audio Subsystem — TI PCM5100A Stereo I2S DAC (via U18 CH445P mux S1*)
  //   - Routed to PCM5100A when S3 drives GPIO 0 (I2S_SWITCH_IN) LOW.
  //   - No MCLK needed (PCM5100A SCK tied to GND -> internal PLL).
  //   - IMPORTANT: GPIO 32 drives PCM5100A XSMT (soft mute, active-LOW).
  //     Drive HIGH to unmute the DAC (needed even when S3 owns the I2S mux!).
  // ==========================================================================
  struct Audio : detail::Defaults::Audio {
    static constexpr uint8_t I2S_PORT = I2S_NUM_0;
    static constexpr gpio_num_t PIN_AMP_ENABLE = GPIO_NUM_32;  // PCM5100A XSMT (HIGH = unmute)
    static constexpr gpio_num_t PIN_MCLK = GPIO_NUM_NC;        // PCM5100A SCK tied to GND (internal PLL)
    static constexpr gpio_num_t PIN_BCK = GPIO_NUM_25;         // ESP32_I2S_DAC_BCK
    static constexpr gpio_num_t PIN_DATA_OUT = GPIO_NUM_26;    // ESP32_I2S_DAC_DIN
    static constexpr gpio_num_t PIN_WS = GPIO_NUM_27;          // ESP32_I2S_DAC_LRCK/WS
    static constexpr gpio_num_t PIN_DATA_IN = GPIO_NUM_NC;
  };

  // Spare / labeled test pins on U14 (not routed to major peripherals on schematic)
  struct Headers {
    static constexpr gpio_num_t PIN_IO2 = GPIO_NUM_2;
    static constexpr gpio_num_t PIN_IO4 = GPIO_NUM_4;
    static constexpr gpio_num_t PIN_IO21 = GPIO_NUM_21;
    static constexpr gpio_num_t PIN_IO33 = GPIO_NUM_33;
  };
};  // struct WaveshareKnob18Aux

// ============================================================================
// Consolidated GPIO Pin-Map Verification (Knob 1.8 Auxiliary ESP32-U4WDH)
// ============================================================================
static_assert(GPIO_NUM_0 == WaveshareKnob18Aux::System::PIN_BOOT);
static_assert(GPIO_NUM_1 == WaveshareKnob18Aux::Usb::PIN_UART_TX);
static_assert(GPIO_NUM_2 == WaveshareKnob18Aux::Headers::PIN_IO2);
static_assert(GPIO_NUM_3 == WaveshareKnob18Aux::Usb::PIN_UART_RX);
static_assert(GPIO_NUM_4 == WaveshareKnob18Aux::Headers::PIN_IO4);
static_assert(GPIO_NUM_18 == WaveshareKnob18Aux::PeerUart::PIN_RX);       // <- S3 TX (GPIO 38)
static_assert(GPIO_NUM_19 == WaveshareKnob18Aux::Knob::PIN_A);            // EC2_A
static_assert(GPIO_NUM_21 == WaveshareKnob18Aux::Headers::PIN_IO21);
static_assert(GPIO_NUM_22 == WaveshareKnob18Aux::Knob::PIN_B);            // EC2_B
static_assert(GPIO_NUM_23 == WaveshareKnob18Aux::PeerUart::PIN_TX);       // -> S3 RX (GPIO 48)
static_assert(GPIO_NUM_25 == WaveshareKnob18Aux::Audio::PIN_BCK);
static_assert(GPIO_NUM_26 == WaveshareKnob18Aux::Audio::PIN_DATA_OUT);
static_assert(GPIO_NUM_27 == WaveshareKnob18Aux::Audio::PIN_WS);
static_assert(GPIO_NUM_32 == WaveshareKnob18Aux::Audio::PIN_AMP_ENABLE);  // PCM5100A XSMT
static_assert(GPIO_NUM_33 == WaveshareKnob18Aux::Headers::PIN_IO33);

}  // namespace halpp::boards
