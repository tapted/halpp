#pragma once

/**
 * @file seeed_xiao_esp32c3.hpp
 * @brief Board configuration preset for Seeed Studio XIAO ESP32-C3.
 *
 * Docs: https://wiki.seeedstudio.com/XIAO_ESP32C3_Getting_Started/
 *
 * Minimal thumb-sized ESP32-C3 breakout board with 11 edge GPIO pins (D0-D10)
 * and no onboard display or user LED. Provides the silkscreen D0-D10 / A0-A3
 * pin aliases and standard I2C, SPI, and UART bus mappings.
 */

#include "halpp/config_defaults.hpp"

namespace halpp::boards {

struct SeeedXiaoEsp32C3 : detail::Defaults {
  // ==========================================================================
  // Silkscreen Edge Header Aliases (D0-D10, A0-A3)
  // ==========================================================================
  struct Headers {
    static constexpr gpio_num_t D0 = GPIO_NUM_2;   // A0 (ADC1_CH2), strapping pin (avoid pulling low at boot)
    static constexpr gpio_num_t D1 = GPIO_NUM_3;   // A1 (ADC1_CH3)
    static constexpr gpio_num_t D2 = GPIO_NUM_4;   // A2 (ADC1_CH4), JTAG MTMS
    static constexpr gpio_num_t D3 = GPIO_NUM_5;   // A3 (ADC2_CH0), JTAG MTDI (ADC2 unreliable with Wi-Fi)
    static constexpr gpio_num_t D4 = GPIO_NUM_6;   // I2C SDA, JTAG MTCK
    static constexpr gpio_num_t D5 = GPIO_NUM_7;   // I2C SCL, JTAG MTDO
    static constexpr gpio_num_t D6 = GPIO_NUM_21;  // UART0 TX (prints boot log)
    static constexpr gpio_num_t D7 = GPIO_NUM_20;  // UART0 RX
    static constexpr gpio_num_t D8 = GPIO_NUM_8;   // SPI SCK, strapping pin (must be HIGH at boot)
    static constexpr gpio_num_t D9 = GPIO_NUM_9;   // SPI MISO, BOOT button / strapping pin
    static constexpr gpio_num_t D10 = GPIO_NUM_10; // SPI MOSI

    static constexpr gpio_num_t A0 = D0;
    static constexpr gpio_num_t A1 = D1;
    static constexpr gpio_num_t A2 = D2;
    static constexpr gpio_num_t A3 = D3;
  };

  struct System : detail::Defaults::System {
    static constexpr gpio_num_t PIN_BOOT = Headers::D9;  // GPIO_NUM_9 (onboard BOOT button)
  };

  struct I2CConfig : detail::Defaults::I2CConfig {
    static constexpr gpio_num_t PIN_SDA = Headers::D4;  // GPIO_NUM_6
    static constexpr gpio_num_t PIN_SCL = Headers::D5;  // GPIO_NUM_7
  };

  struct SpiBus : detail::Defaults::SpiBus {
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = Headers::D8;  // GPIO_NUM_8
    static constexpr gpio_num_t PIN_MISO = Headers::D9;          // GPIO_NUM_9
    static constexpr gpio_num_t PIN_MOSI = Headers::D10;         // GPIO_NUM_10
  };

  struct Usb : detail::Defaults::Usb {
    static constexpr gpio_num_t PIN_USB_DM = GPIO_NUM_18;   // Native USB Serial/JTAG D-
    static constexpr gpio_num_t PIN_USB_DP = GPIO_NUM_19;   // Native USB Serial/JTAG D+
    static constexpr gpio_num_t PIN_UART_TX = Headers::D6;  // GPIO_NUM_21 (UART0 TX)
    static constexpr gpio_num_t PIN_UART_RX = Headers::D7;  // GPIO_NUM_20 (UART0 RX)
  };
};  // struct SeeedXiaoEsp32C3

// ============================================================================
// Consolidated Edge Pin-Map Verification (Seeed Studio XIAO ESP32-C3)
// ============================================================================
static_assert(GPIO_NUM_2 == SeeedXiaoEsp32C3::Headers::D0);
static_assert(GPIO_NUM_3 == SeeedXiaoEsp32C3::Headers::D1);
static_assert(GPIO_NUM_4 == SeeedXiaoEsp32C3::Headers::D2);
static_assert(GPIO_NUM_5 == SeeedXiaoEsp32C3::Headers::D3);
static_assert(GPIO_NUM_6 == SeeedXiaoEsp32C3::I2CConfig::PIN_SDA);
static_assert(GPIO_NUM_7 == SeeedXiaoEsp32C3::I2CConfig::PIN_SCL);
static_assert(GPIO_NUM_8 == SeeedXiaoEsp32C3::SpiBus::PIN_SERIAL_CLOCK);
static_assert(GPIO_NUM_9 == SeeedXiaoEsp32C3::System::PIN_BOOT);
static_assert(GPIO_NUM_9 == SeeedXiaoEsp32C3::SpiBus::PIN_MISO);
static_assert(GPIO_NUM_10 == SeeedXiaoEsp32C3::SpiBus::PIN_MOSI);
static_assert(GPIO_NUM_18 == SeeedXiaoEsp32C3::Usb::PIN_USB_DM);
static_assert(GPIO_NUM_19 == SeeedXiaoEsp32C3::Usb::PIN_USB_DP);
static_assert(GPIO_NUM_20 == SeeedXiaoEsp32C3::Usb::PIN_UART_RX);
static_assert(GPIO_NUM_21 == SeeedXiaoEsp32C3::Usb::PIN_UART_TX);

}  // namespace halpp::boards
