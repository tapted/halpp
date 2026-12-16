#pragma once

/**
 * @file waveshare_185c_v2.hpp
 * @brief Board configuration preset for Waveshare ESP32-S3-Touch-LCD-1.85C V2.
 *
 * Docs: https://docs.waveshare.com/ESP32-S3-Touch-LCD-1.85C
 *
 * Optional managed-component drivers (esp_io_expander_tca9554, esp_lcd_st77916,
 * esp_lcd_touch_cst816s) are guarded with __has_include so projects only need to
 * require the peripherals they actually use.
 */

#include "halpp/config_defaults.hpp"

#if __has_include(<esp_io_expander.h>)
#include <esp_io_expander.h>
#endif

#if __has_include(<esp_io_expander_tca9554.h>)
#include <esp_io_expander_tca9554.h>
#endif

#if __has_include(<esp_lcd_st77916.h>)
#include <esp_lcd_st77916.h>
#include "halpp/display/vendors/st77916.hpp"
#endif

#if __has_include(<esp_lcd_touch_cst816s.h>)
#include <esp_lcd_touch_cst816s.h>
#endif

namespace halpp::boards {

struct Waveshare185CV2 : detail::Defaults {
  struct System : detail::Defaults::System {
    static constexpr gpio_num_t PIN_BOOT = GPIO_NUM_0;  // Boot mode control strapping pin
  };

  struct SpiBus : detail::Defaults::SpiBus {
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_40;  // Serial Clock (SCK)

    // QSPI Data Lanes
    static constexpr gpio_num_t PIN_QSPI_SDA_0 = GPIO_NUM_46;
    static constexpr gpio_num_t PIN_QSPI_SDA_1 = GPIO_NUM_45;  // Strapping pin: VDD_SPI voltage
    static constexpr gpio_num_t PIN_QSPI_SDA_2 = GPIO_NUM_42;
    static constexpr gpio_num_t PIN_QSPI_SDA_3 = GPIO_NUM_41;
  };

  struct Usb : detail::Defaults::Usb {
    static constexpr gpio_num_t PIN_USB_DM = GPIO_NUM_19;   // USB D-
    static constexpr gpio_num_t PIN_USB_DP = GPIO_NUM_20;   // USB D+
    static constexpr gpio_num_t PIN_UART_TX = GPIO_NUM_43;  // USB-UART TX (to PC)
    static constexpr gpio_num_t PIN_UART_RX = GPIO_NUM_44;  // USB-UART RX (from PC)
  };

  // ==========================================================================
  // I2C Bus Configuration (Shared by Touch, RTC, and IO Expander)
  // ==========================================================================
  struct I2CConfig : detail::Defaults::I2CConfig {
    static constexpr gpio_num_t PIN_SDA = GPIO_NUM_11;
    static constexpr gpio_num_t PIN_SCL = GPIO_NUM_10;

    // Onboard Device Addresses
    static constexpr uint8_t ADDR_EXIO = 0x20;  // TCA9554 IO Expander
    static constexpr uint8_t ADDR_RTC = 0x51;   // PCF85063A
  };

  // ==========================================================================
  // Extended I/O Pins (TCA9554 Port Expander, Address 0x20)
  // ==========================================================================
  struct Exio : detail::Defaults::Exio {
#if __has_include(<esp_io_expander_tca9554.h>)
    static constexpr auto NEW_EXIO_FUNC = esp_io_expander_new_i2c_tca9554;
#endif
    static constexpr uint8_t I2C_ADDRESS = I2CConfig::ADDR_EXIO;

#if __has_include(<esp_io_expander.h>)
    // TCA9554 pin masks (0-indexed bitmasks; 1-indexed EXIO_1..EXIO_8 on schematic)
    static constexpr esp_io_expander_pin_num_t PIN_MASK_TP_RST = IO_EXPANDER_PIN_NUM_0;   // EXIO_1: Touch Reset
    static constexpr esp_io_expander_pin_num_t PIN_MASK_LCD_RST = IO_EXPANDER_PIN_NUM_1;  // EXIO_2: LCD Reset
    static constexpr esp_io_expander_pin_num_t PIN_MASK_SD_D3 = IO_EXPANDER_PIN_NUM_2;    // EXIO_3: SD Card Data 3
    static constexpr esp_io_expander_pin_num_t PIN_MASK_RTC_INT = IO_EXPANDER_PIN_NUM_3;  // EXIO_4: RTC Interrupt

    // User Accessible Extraction Header (J1 / J7)
    static constexpr esp_io_expander_pin_num_t PIN_MASK_EXT5 = IO_EXPANDER_PIN_NUM_4;  // J7 header pin 28
    static constexpr esp_io_expander_pin_num_t PIN_MASK_EXT6 = IO_EXPANDER_PIN_NUM_5;  // J7 header pin 26
    static constexpr esp_io_expander_pin_num_t PIN_MASK_EXT7 = IO_EXPANDER_PIN_NUM_6;  // J7 header pin 24
    static constexpr esp_io_expander_pin_num_t PIN_MASK_EXT8 = IO_EXPANDER_PIN_NUM_7;  // J7 header pin 22
#endif
  };

  struct Battery : detail::Defaults::Battery {
    static constexpr gpio_num_t PIN_ADC = GPIO_NUM_8;  // Battery Voltage Sensing
    static constexpr adc_unit_t ADC_UNIT = ADC_UNIT_1;
    static constexpr adc_channel_t ADC_CHANNEL = ADC_CHANNEL_7;  // GPIO_NUM_8 on ESP32-S3
    static constexpr adc_atten_t ADC_ATTEN = ADC_ATTEN_DB_12;
    static constexpr float VOLTAGE_DIVIDER = 3.0f;
    static constexpr float MEASUREMENT_OFFSET = 0.966667f;
  };

  struct Display : detail::Defaults::Display {
    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_21;     // Chip Select (CS)
    static constexpr gpio_num_t PIN_TEARING_EFFECT = GPIO_NUM_18;  // Tearing Effect (TE)
    static constexpr gpio_num_t PIN_BACKLIGHT_PWM = GPIO_NUM_5;

#if __has_include(<esp_io_expander.h>)
    static constexpr esp_io_expander_pin_num_t PIN_MASK_RESET = Exio::PIN_MASK_LCD_RST;
#endif
    static constexpr uint8_t LCD_COMMAND_BITS = 32;

    static constexpr uint16_t WIDTH = 360;
    static constexpr uint16_t HEIGHT = 360;
    static constexpr uint8_t BACKLIGHT_DEFAULT = 90;

#if __has_include(<esp_lcd_st77916.h>)
    static constexpr auto NEW_PANEL_FUNC = esp_lcd_new_panel_st77916;
    static constexpr const void* VENDOR_CONFIG = &display::vendors::st77916_waveshare_185c_config;
    static constexpr auto SET_IDLE_MODE_FUNC = display::vendors::st77916_qspi_set_idle_mode;
    static constexpr auto SET_SLEEP_FUNC = display::vendors::st77916_qspi_set_sleep;
#endif
    static constexpr bool SKIP_RESET = true;  // Reset is done via EXIO, not GPIO.
    static constexpr bool INVERT_COLORS = true;
  };

  struct lvgl : detail::Defaults::lvgl {
    static constexpr uint32_t BUFFER_FRACTION = 10;
    static constexpr bool USE_RGB565_SWAPPED = true;
  };

  struct Touch : detail::Defaults::Touch {
    static constexpr uint8_t I2C_ADDRESS = 0x15;             // CST816S
    static constexpr gpio_num_t PIN_INTERRUPT = GPIO_NUM_4;  // Touch Interrupt
#if __has_include(<esp_io_expander.h>)
    static constexpr esp_io_expander_pin_num_t PIN_MASK_RESET = Exio::PIN_MASK_TP_RST;
#endif
#if __has_include(<esp_lcd_touch_cst816s.h>)
    static constexpr auto NEW_TOUCH_FUNC = esp_lcd_touch_new_i2c_cst816s;
#endif
  };

  // ==========================================================================
  // SD Card Interface (1-wire SDIO; D3 handled by EXIO_3 on TCA9554)
  // ==========================================================================
  struct SdCard : detail::Defaults::SdCard {
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_14;  // SD Clock (CLK)
    static constexpr gpio_num_t PIN_MOSI = GPIO_NUM_17;          // SD Command (CMD)
    static constexpr gpio_num_t PIN_MISO = GPIO_NUM_16;          // SD Data 0 (D0)
    static constexpr gpio_num_t PIN_CLK = PIN_SERIAL_CLOCK;
    static constexpr gpio_num_t PIN_CMD = PIN_MOSI;
    static constexpr gpio_num_t PIN_D0 = PIN_MISO;
  };

  struct Audio : detail::Defaults::Audio {
    static constexpr uint8_t DEFAULT_VOLUME = 70;
    static constexpr gpio_num_t PIN_AMP_ENABLE = GPIO_NUM_15;  // Speaker Amplifier Mute/Enable
    static constexpr gpio_num_t PIN_MCLK = GPIO_NUM_2;         // I2S Master Clock (MCLK)
    static constexpr gpio_num_t PIN_WS = GPIO_NUM_38;
    static constexpr gpio_num_t PIN_DATA_IN = GPIO_NUM_39;   // Data from Mic (ES7210)
    static constexpr gpio_num_t PIN_DATA_OUT = GPIO_NUM_47;  // Data to Speaker (ES8311)
    static constexpr gpio_num_t PIN_BCK = GPIO_NUM_48;       // I2S Bit Clock

    // --- Waveshare ESP32-S3-Touch-LCD-1.85C V2 (ES8311 mono speaker + ES7210 4-slot TDM AEC) ---
    static constexpr bool SPEAKER_IS_STEREO = false;      // Single mono speaker on ES8311
    static constexpr uint8_t SPEAKER_I2C_ADDRESS = 0x18;  // ES8311 DAC
    static constexpr uint8_t MIC_I2C_ADDRESS = 0x40;      // ES7210 ADC
    static constexpr uint8_t RX_TDM_SLOTS = 4;          // 4 x 16-bit slots -> 64 * fs BCLK
    static constexpr uint16_t RX_TDM_SLOT_MASK = 0x0F;  // Active slots 0..3 (0 = auto-enable all)
  };

  // ==========================================================================
  // Miscellaneous & Extraction Headers
  // ==========================================================================
  struct Headers {
    // Extraction Pins (General Purpose Headers J9)
    static constexpr gpio_num_t PIN_EXT1 = GPIO_NUM_1;
    static constexpr gpio_num_t PIN_EXT3 = GPIO_NUM_3;
    static constexpr gpio_num_t PIN_EXT6 = GPIO_NUM_6;
    static constexpr gpio_num_t PIN_EXT7 = GPIO_NUM_7;
    static constexpr gpio_num_t PIN_EXT12 = GPIO_NUM_12;
    static constexpr gpio_num_t PIN_EXT13 = GPIO_NUM_13;

    // J9 Secondary Header Pins
    // WARNING: On the N16R8 (Octal PSRAM) variant, GPIO 33-37 are occupied by
    // internal OPI PSRAM and cannot be used as general-purpose GPIOs.
    static constexpr gpio_num_t PIN_HDR_33 = GPIO_NUM_33;
    static constexpr gpio_num_t PIN_HDR_34 = GPIO_NUM_34;
    static constexpr gpio_num_t PIN_HDR_35 = GPIO_NUM_35;
    static constexpr gpio_num_t PIN_HDR_36 = GPIO_NUM_36;
    static constexpr gpio_num_t PIN_HDR_37 = GPIO_NUM_37;
  };
};  // struct Waveshare185CV2

// ============================================================================
// Consolidated GPIO Pin-Map Verification (Waveshare 1.85C V2)
// ============================================================================
static_assert(GPIO_NUM_0 == Waveshare185CV2::System::PIN_BOOT);  // Boot mode control strapping pin
static_assert(GPIO_NUM_1 == Waveshare185CV2::Headers::PIN_EXT1);
static_assert(GPIO_NUM_2 == Waveshare185CV2::Audio::PIN_MCLK);  // I2S Master Clock (MCLK)
static_assert(GPIO_NUM_3 == Waveshare185CV2::Headers::PIN_EXT3);
static_assert(GPIO_NUM_4 == Waveshare185CV2::Touch::PIN_INTERRUPT);  // Touch Interrupt
static_assert(GPIO_NUM_5 == Waveshare185CV2::Display::PIN_BACKLIGHT_PWM);
static_assert(GPIO_NUM_6 == Waveshare185CV2::Headers::PIN_EXT6);
static_assert(GPIO_NUM_7 == Waveshare185CV2::Headers::PIN_EXT7);
static_assert(GPIO_NUM_8 == Waveshare185CV2::Battery::PIN_ADC);
// What's Pin 9? The docs said it was the backlight PWM, but it's actually GPIO 5.
// 5 was "internal occupancy" maybe that's meant to be 9.
// static_assert(GPIO_NUM_9 == Waveshare185CV2::Display::PIN_BACKLIGHT_PWM);  // Backlight PWM control
static_assert(GPIO_NUM_10 == Waveshare185CV2::I2CConfig::PIN_SCL);
static_assert(GPIO_NUM_11 == Waveshare185CV2::I2CConfig::PIN_SDA);
static_assert(GPIO_NUM_12 == Waveshare185CV2::Headers::PIN_EXT12);
static_assert(GPIO_NUM_13 == Waveshare185CV2::Headers::PIN_EXT13);
static_assert(GPIO_NUM_14 == Waveshare185CV2::SdCard::PIN_CLK);
static_assert(GPIO_NUM_15 == Waveshare185CV2::Audio::PIN_AMP_ENABLE);  // Speaker Amplifier Mute/Enable
static_assert(GPIO_NUM_16 == Waveshare185CV2::SdCard::PIN_D0);
static_assert(GPIO_NUM_17 == Waveshare185CV2::SdCard::PIN_CMD);
static_assert(GPIO_NUM_18 == Waveshare185CV2::Display::PIN_TEARING_EFFECT);  // Tearing Effect (TE)
static_assert(GPIO_NUM_19 == Waveshare185CV2::Usb::PIN_USB_DM);              // USB D-
static_assert(GPIO_NUM_20 == Waveshare185CV2::Usb::PIN_USB_DP);              // USB D+
static_assert(GPIO_NUM_21 == Waveshare185CV2::Display::PIN_CHIP_SELECT);     // Chip Select (CS)

// (GPIO 22-25 do not exist on ESP32-S3; GPIO 26-32 are internal SPI Flash/PSRAM.)

static_assert(GPIO_NUM_33 == Waveshare185CV2::Headers::PIN_HDR_33);
static_assert(GPIO_NUM_34 == Waveshare185CV2::Headers::PIN_HDR_34);
static_assert(GPIO_NUM_35 == Waveshare185CV2::Headers::PIN_HDR_35);
static_assert(GPIO_NUM_36 == Waveshare185CV2::Headers::PIN_HDR_36);
static_assert(GPIO_NUM_37 == Waveshare185CV2::Headers::PIN_HDR_37);
static_assert(GPIO_NUM_38 == Waveshare185CV2::Audio::PIN_WS);
static_assert(GPIO_NUM_39 == Waveshare185CV2::Audio::PIN_DATA_IN);        // Data from Mic (ES7210)
static_assert(GPIO_NUM_40 == Waveshare185CV2::SpiBus::PIN_SERIAL_CLOCK);  // Serial Clock (SCK)
static_assert(GPIO_NUM_41 == Waveshare185CV2::SpiBus::PIN_QSPI_SDA_3);
static_assert(GPIO_NUM_42 == Waveshare185CV2::SpiBus::PIN_QSPI_SDA_2);
static_assert(GPIO_NUM_43 == Waveshare185CV2::Usb::PIN_UART_TX);
static_assert(GPIO_NUM_44 == Waveshare185CV2::Usb::PIN_UART_RX);
static_assert(GPIO_NUM_45 == Waveshare185CV2::SpiBus::PIN_QSPI_SDA_1);
static_assert(GPIO_NUM_46 == Waveshare185CV2::SpiBus::PIN_QSPI_SDA_0);
static_assert(GPIO_NUM_47 == Waveshare185CV2::Audio::PIN_DATA_OUT);  // Data to Speaker (ES8311)
static_assert(GPIO_NUM_48 == Waveshare185CV2::Audio::PIN_BCK);       // I2S Bit Clock

#if __has_include(<esp_io_expander.h>)
static_assert(IO_EXPANDER_PIN_NUM_0 == Waveshare185CV2::Touch::PIN_MASK_RESET);
static_assert(IO_EXPANDER_PIN_NUM_1 == Waveshare185CV2::Display::PIN_MASK_RESET);
#endif

}  // namespace halpp::boards
