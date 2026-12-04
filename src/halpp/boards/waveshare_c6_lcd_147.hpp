#pragma once

/**
 * @file waveshare_c6_lcd_147.hpp
 * @brief Board configuration preset for Waveshare ESP32-C6-LCD-1.47.
 *
 * Docs: https://docs.waveshare.com/ESP32-C6-LCD-1.47
 *
 * Features an ESP32-C6FH4 SoC, 1.47-inch 172x320 ST7789 SPI TFT LCD, MicroSD
 * (TF) card slot sharing the SPI bus, and an onboard WS2812 RGB LED.
 */

#include "halpp/config_defaults.hpp"

#if __has_include(<esp_lcd_panel_st7789.h>)
#include <esp_lcd_panel_st7789.h>
#endif

namespace halpp::boards {

struct WaveshareC6Lcd147 : detail::Defaults {
  struct System : detail::Defaults::System {
    static constexpr gpio_num_t PIN_BOOT = GPIO_NUM_9;  // C6 BOOT button / strapping pin
  };

  // ==========================================================================
  // SPI Bus (Shared by ST7789 LCD and MicroSD TF Card Slot)
  // ==========================================================================
  struct SpiBus : detail::Defaults::SpiBus {
    static constexpr uint32_t SPI_CLK_WRITE_HZ = 40 * 1000 * 1000;  // 40MHz for ST7789 write
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_7;      // SCK (LCD + SD)
    static constexpr gpio_num_t PIN_MISO = GPIO_NUM_5;              // Shared with SdCard DAT0
    static constexpr gpio_num_t PIN_MOSI = GPIO_NUM_6;              // MOSI (LCD DIN + SD CMD)
  };

  struct Usb : detail::Defaults::Usb {
    static constexpr gpio_num_t PIN_UART_TX = GPIO_NUM_16;  // UART0 TX
    static constexpr gpio_num_t PIN_UART_RX = GPIO_NUM_17;  // UART0 RX
  };

  // Default I2C pins routed to breakout headers
  struct I2CConfig : detail::Defaults::I2CConfig {
    static constexpr gpio_num_t PIN_SDA = GPIO_NUM_18;
    static constexpr gpio_num_t PIN_SCL = GPIO_NUM_19;
  };

  // ==========================================================================
  // 1.47-inch 172x320 ST7789 SPI TFT Display
  // ==========================================================================
  struct Display : detail::Defaults::Display {
    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_14;    // LCD CS
    static constexpr gpio_num_t PIN_DATA_COMMAND = GPIO_NUM_15;   // LCD DC
    static constexpr gpio_num_t PIN_RESET = GPIO_NUM_21;          // LCD RST
    static constexpr gpio_num_t PIN_BACKLIGHT_PWM = GPIO_NUM_22;  // LCD Backlight PWM

    static constexpr uint16_t WIDTH = 172;
    static constexpr uint16_t HEIGHT = 320;
    static constexpr uint16_t X_GAP = 34;  // The 172x320 Magic Offset
    static constexpr lcd_rgb_element_order_t RGB_ELEMENT_ORDER = LCD_RGB_ELEMENT_ORDER_BGR;
    static constexpr lcd_rgb_data_endian_t DATA_ENDIAN = LCD_RGB_DATA_ENDIAN_LITTLE;
    static constexpr bool INVERT_COLORS = true;
    static constexpr uint8_t BACKLIGHT_DEFAULT = 30;

#if __has_include(<esp_lcd_panel_st7789.h>)
    static constexpr auto NEW_PANEL_FUNC = esp_lcd_new_panel_st7789;
#endif
  };

  struct lvgl : detail::Defaults::lvgl {
    static constexpr uint32_t BUFFER_FRACTION = 10;
  };

  // ==========================================================================
  // Onboard WS2812 RGB Indicator LED
  // ==========================================================================
  struct IndicatorLed : detail::Defaults::IndicatorLed {
    static constexpr gpio_num_t PIN_RGB = GPIO_NUM_8;  // Addressable RGB LED
  };

  // ==========================================================================
  // MicroSD (TF) Card Slot (SPI Mode, shared bus with LCD)
  // ==========================================================================
  struct SdCard : detail::Defaults::SdCard {
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_7;  // SD CLK (shared with LCD)
    static constexpr gpio_num_t PIN_MISO = GPIO_NUM_5;          // SD DAT0
    static constexpr gpio_num_t PIN_MOSI = GPIO_NUM_6;          // SD CMD (shared with LCD)
    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_4;   // SD CS
  };
};  // struct WaveshareC6Lcd147

// ============================================================================
// Consolidated GPIO Pin-Map Verification (Waveshare ESP32-C6-LCD-1.47)
// ============================================================================
static_assert(GPIO_NUM_4 == WaveshareC6Lcd147::SdCard::PIN_CHIP_SELECT);
static_assert(GPIO_NUM_5 == WaveshareC6Lcd147::SpiBus::PIN_MISO);
static_assert(GPIO_NUM_5 == WaveshareC6Lcd147::SdCard::PIN_MISO);
static_assert(GPIO_NUM_6 == WaveshareC6Lcd147::SpiBus::PIN_MOSI);
static_assert(GPIO_NUM_6 == WaveshareC6Lcd147::SdCard::PIN_MOSI);
static_assert(GPIO_NUM_7 == WaveshareC6Lcd147::SpiBus::PIN_SERIAL_CLOCK);
static_assert(GPIO_NUM_7 == WaveshareC6Lcd147::SdCard::PIN_SERIAL_CLOCK);
static_assert(GPIO_NUM_8 == WaveshareC6Lcd147::IndicatorLed::PIN_RGB);
static_assert(GPIO_NUM_9 == WaveshareC6Lcd147::System::PIN_BOOT);
static_assert(GPIO_NUM_14 == WaveshareC6Lcd147::Display::PIN_CHIP_SELECT);
static_assert(GPIO_NUM_15 == WaveshareC6Lcd147::Display::PIN_DATA_COMMAND);
static_assert(GPIO_NUM_16 == WaveshareC6Lcd147::Usb::PIN_UART_TX);
static_assert(GPIO_NUM_17 == WaveshareC6Lcd147::Usb::PIN_UART_RX);
static_assert(GPIO_NUM_18 == WaveshareC6Lcd147::I2CConfig::PIN_SDA);
static_assert(GPIO_NUM_19 == WaveshareC6Lcd147::I2CConfig::PIN_SCL);
static_assert(GPIO_NUM_21 == WaveshareC6Lcd147::Display::PIN_RESET);
static_assert(GPIO_NUM_22 == WaveshareC6Lcd147::Display::PIN_BACKLIGHT_PWM);

}  // namespace halpp::boards
