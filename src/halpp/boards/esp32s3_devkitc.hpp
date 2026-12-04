#pragma once

/**
 * @file esp32s3_devkitc.hpp
 * @brief Generic board configuration preset for ESP32-S3-DevKitC-1 (v1.0).
 *
 * Serves as a clean starting point for breadboard / custom-wired ESP32-S3
 * DevKitC projects. Maps the native USB/UART pins, strapping pins, default
 * FSPI (SPI2) IOMUX pins, common I2C defaults (GPIO 8/9), and the onboard
 * WS2812 RGB indicator LED (GPIO 48 on v1.0; override to GPIO 38 on v1.1).
 */

#include "halpp/config_defaults.hpp"

namespace halpp::boards {

struct Esp32S3DevKitC : detail::Defaults {
  struct System : detail::Defaults::System {
    static constexpr gpio_num_t PIN_BOOT = GPIO_NUM_0;   // Boot mode control strapping pin
    static constexpr gpio_num_t PIN_VSPI = GPIO_NUM_45;  // VDD_SPI voltage strapping pin
    static constexpr gpio_num_t PIN_LOG = GPIO_NUM_46;   // ROM log output strapping pin
  };

  struct Usb : detail::Defaults::Usb {
    static constexpr gpio_num_t PIN_USB_DM = GPIO_NUM_19;   // Native USB D-
    static constexpr gpio_num_t PIN_USB_DP = GPIO_NUM_20;   // Native USB D+
    static constexpr gpio_num_t PIN_UART_TX = GPIO_NUM_43;  // UART0 TX (to USB-UART bridge)
    static constexpr gpio_num_t PIN_UART_RX = GPIO_NUM_44;  // UART0 RX (from USB-UART bridge)
  };

  // Common I2C breakout defaults (note: GPIO 9 overlaps FSPIHD if QSPI is used)
  struct I2CConfig : detail::Defaults::I2CConfig {
    static constexpr gpio_num_t PIN_SDA = GPIO_NUM_8;
    static constexpr gpio_num_t PIN_SCL = GPIO_NUM_9;
  };

  // Default ESP32-S3 FSPI (SPI2) IOMUX pins
  struct SpiBus : detail::Defaults::SpiBus {
    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_10;   // FSPICS0
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_12;  // FSPICLK
    static constexpr gpio_num_t PIN_MOSI = GPIO_NUM_11;          // FSPID
    static constexpr gpio_num_t PIN_MISO = GPIO_NUM_13;          // FSPIQ
    static constexpr gpio_num_t PIN_QSPI_SDA_0 = GPIO_NUM_11;    // FSPID
    static constexpr gpio_num_t PIN_QSPI_SDA_1 = GPIO_NUM_13;    // FSPIQ
    static constexpr gpio_num_t PIN_QSPI_SDA_2 = GPIO_NUM_14;    // FSPIWP
    static constexpr gpio_num_t PIN_QSPI_SDA_3 = GPIO_NUM_9;     // FSPIHD
  };

  // Onboard addressable WS2812 RGB LED (GPIO 48 on DevKitC-1 v1.0; override to GPIO 38 on v1.1)
  struct IndicatorLed : detail::Defaults::IndicatorLed {
    static constexpr gpio_num_t PIN_RGB = GPIO_NUM_48;
  };
};  // struct Esp32S3DevKitC

// ============================================================================
// Standard DevKitC-1 Pin-Map Verification
// ============================================================================
static_assert(GPIO_NUM_0 == Esp32S3DevKitC::System::PIN_BOOT);
static_assert(GPIO_NUM_8 == Esp32S3DevKitC::I2CConfig::PIN_SDA);
static_assert(GPIO_NUM_9 == Esp32S3DevKitC::I2CConfig::PIN_SCL);
static_assert(GPIO_NUM_10 == Esp32S3DevKitC::SpiBus::PIN_CHIP_SELECT);
static_assert(GPIO_NUM_11 == Esp32S3DevKitC::SpiBus::PIN_MOSI);
static_assert(GPIO_NUM_12 == Esp32S3DevKitC::SpiBus::PIN_SERIAL_CLOCK);
static_assert(GPIO_NUM_13 == Esp32S3DevKitC::SpiBus::PIN_MISO);
static_assert(GPIO_NUM_19 == Esp32S3DevKitC::Usb::PIN_USB_DM);
static_assert(GPIO_NUM_20 == Esp32S3DevKitC::Usb::PIN_USB_DP);
static_assert(GPIO_NUM_43 == Esp32S3DevKitC::Usb::PIN_UART_TX);
static_assert(GPIO_NUM_44 == Esp32S3DevKitC::Usb::PIN_UART_RX);
static_assert(GPIO_NUM_45 == Esp32S3DevKitC::System::PIN_VSPI);
static_assert(GPIO_NUM_46 == Esp32S3DevKitC::System::PIN_LOG);
static_assert(GPIO_NUM_48 == Esp32S3DevKitC::IndicatorLed::PIN_RGB);

}  // namespace halpp::boards
