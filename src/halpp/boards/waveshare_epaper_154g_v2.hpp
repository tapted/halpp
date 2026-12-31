#pragma once

/**
 * @file waveshare_epaper_154g_v2.hpp
 * @brief Board configuration preset for Waveshare ESP32-S3-ePaper-1.54G V2.
 *
 * Wiki: https://docs.waveshare.com/ESP32-S3-ePaper-1.54G
 * Hardware notes: waveshare_epaper_154g_v2.md
 *
 * Hardware summary (V2 revision — ESP32-S3-PICO-1-N8R8, 8 MB QSPI Flash, 8 MB OPI PSRAM):
 *   - 1.54" 200x200 4-color (Black/White/Yellow/Red) e-Paper display (JD79660AA, 4-wire SPI)
 *   - Switched peripheral rails via AO3401 P-ch MOSFETs (active-LOW):
 *       GPIO 6  (EPD3V3_EN) -> e-Paper 3.3V
 *       GPIO 42 (PA_EN)     -> Audio island PAVCC/A3V3 (ES8311 + NS4150B + MIC2)
 *   - Soft-power battery latch (AO3401 + 8050 NPN):
 *       GPIO 17 (BAT_Control, active-HIGH) must be latched at boot and held during deep sleep
 *       GPIO 18 (BAT_KEY / Key2 PWR, active-LOW)
 *   - ETA6098 LiPo charger (standalone, no I2C; STAT drives red die of dual LED L2)
 *   - Battery ADC on GPIO 4 (ADC1_CH3) via 200k / 200k 2:1 voltage divider
 *   - Shared I2C bus (GPIO 47 SDA, GPIO 48 SCL, external 4.7k pull-ups):
 *       PCF85063ATL RTC (0x51, VBAT-backed, INT -> GPIO 5)
 *       SHTC3 Temp/Humidity sensor (0x70)
 *       ES8311 Audio Codec (0x18, Speaker DAC + analog MEMS Mic ADC; requires PA_EN active)
 *   - NS4150B mono speaker amplifier (PA_CTRL -> GPIO 46, active-HIGH)
 *   - 1-bit SDMMC TF card slot (CLK 39, D0 40, CMD 41)
 *   - Active-LOW green status LED on GPIO 3 (L2 dual-LED package)
 *   - Native USB on GPIO 19/20 (no onboard USB-UART bridge)
 */

#include "halpp/config_defaults.hpp"
#include "halpp/display/jd79660.hpp"

namespace halpp::boards {

struct WaveshareEpaper154gV2 : detail::Defaults {
  struct System : detail::Defaults::System {
    static constexpr gpio_num_t PIN_BOOT = GPIO_NUM_0;  // Key1 BOOT0 (active-LOW, 10k pull-up R1)
  };

  // ==========================================================================
  // Power Management, Soft-Power Latch & Switched Rails
  // ==========================================================================
  struct Power : detail::Defaults::Power {
    // Active-HIGH VBAT latch (T2 NPN -> Q4 AO3401). Must be driven HIGH at boot on battery
    // power and held via rtc_gpio_hold_en() across ESP32 deep sleep. Driving LOW cuts VSYS (~0 uA).
    static constexpr gpio_num_t PIN_VBAT_LATCH = GPIO_NUM_17;  // BAT_Control
    static constexpr bool VBAT_LATCH_ACTIVE_HIGH = true;

    // Power button input (Key2 PWR via D9 Schottky, active-LOW, 10k pull-up R33).
    static constexpr gpio_num_t PIN_PWR_BUTTON = GPIO_NUM_18;  // BAT_KEY
    static constexpr bool PWR_BUTTON_ACTIVE_LOW = true;

    // Switched 3.3V rail for e-Paper panel (Q2 AO3401, 10k pull-up R71 -> active-LOW).
    static constexpr gpio_num_t PIN_EPD_POWER = GPIO_NUM_6;  // EPD3V3_EN
    static constexpr bool EPD_POWER_ACTIVE_LOW = true;

    // Switched 3.3V rail for Audio island (Q6 AO3401, 10k pull-up R73 -> active-LOW).
    // Gates power to ES8311, NS4150B, and MIC2.
    static constexpr gpio_num_t PIN_AUDIO_POWER = GPIO_NUM_42;  // PA_EN
    static constexpr bool AUDIO_POWER_ACTIVE_LOW = true;

    // PCF85063ATL open-drain alarm/timer interrupt (active-LOW, RTC GPIO domain).
    // NOTE: No external pull-up resistor on PCB — deep sleep MUST enable rtc_gpio_pullup_en()
    // and keep ESP_PD_DOMAIN_RTC_PERIPH powered so GPIO 5 does not float LOW!
    static constexpr gpio_num_t PIN_RTC_INT = GPIO_NUM_5;  // RTC_INT
  };

  // ==========================================================================
  // 4-Wire SPI Bus (e-Paper Display, BS tied to GND via R48)
  // Explicitly clears S3 QSPI target defaults so init_spi_display() uses standard SPI.
  // ==========================================================================
  struct SpiBus : detail::Defaults::SpiBus {
    static constexpr spi_host_device_t SPI_HOST = SPI2_HOST;
    static constexpr uint32_t SPI_CLK_WRITE_HZ = 20 * 1000 * 1000;  // 20 MHz

    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_12;  // EPD_SCLK
    static constexpr gpio_num_t PIN_MOSI = GPIO_NUM_13;          // EPD_SDI
    static constexpr gpio_num_t PIN_MISO = GPIO_NUM_NC;          // Write-only EPD interface

    static constexpr gpio_num_t PIN_QSPI_SDA_0 = GPIO_NUM_NC;
    static constexpr gpio_num_t PIN_QSPI_SDA_1 = GPIO_NUM_NC;
    static constexpr gpio_num_t PIN_QSPI_SDA_2 = GPIO_NUM_NC;
    static constexpr gpio_num_t PIN_QSPI_SDA_3 = GPIO_NUM_NC;
  };

  // ==========================================================================
  // 1.54" 200x200 4-Color (BWRY) e-Paper Display (JD79660AA)
  // ==========================================================================
  struct Display : detail::Defaults::Display {
    using DisplayType = halpp::Jd79660;

    static constexpr uint16_t WIDTH = 200;
    static constexpr uint16_t HEIGHT = 200;
    // LVGL renders into an RGB565 buffer; Jd79660 quantizes/dithers to 2-bpp BWRY (10,000 bytes).
    static constexpr uint8_t BITS_PER_PIXEL = 16;

    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_11;   // EPD_CS
    static constexpr gpio_num_t PIN_DATA_COMMAND = GPIO_NUM_10;  // EPD_D/C
    static constexpr gpio_num_t PIN_RESET = GPIO_NUM_9;          // EPD_RST (active-LOW)
    static constexpr gpio_num_t PIN_BUSY = GPIO_NUM_8;  // EPD_BUSY (BUSY_N: 0=busy, 1=idle)
    static constexpr bool BUSY_ACTIVE_LOW = true;
    static constexpr gpio_num_t PIN_POWER_ENABLE = Power::PIN_EPD_POWER;  // GPIO 6 (active-LOW)
    static constexpr bool POWER_ENABLE_ACTIVE_LOW = Power::EPD_POWER_ACTIVE_LOW;
    static constexpr gpio_num_t PIN_BACKLIGHT_PWM = GPIO_NUM_NC;
  };

  struct lvgl : detail::Defaults::lvgl {
    // Full 200x200 RGB565 frame (80 KB) in 8 MB OPI PSRAM avoids strip boundaries during dithering
    // and keeps internal SRAM free for Wi-Fi/TLS/OTA.
    static constexpr bool DOUBLE_BUFFERED = false;
    static constexpr uint32_t BUFFER_FRACTION = 1;
    static constexpr bool USE_PSRAM_BUFFER = true;
    static constexpr bool USE_RGB565_SWAPPED = false;
  };

  // ==========================================================================
  // Shared I2C Bus (4.7k external pull-ups R20, R70)
  // ==========================================================================
  struct I2CConfig : detail::Defaults::I2CConfig {
    static constexpr gpio_num_t PIN_SDA = GPIO_NUM_47;  // I2C_SDA
    static constexpr gpio_num_t PIN_SCL = GPIO_NUM_48;  // I2C_SCL

    static constexpr uint8_t ADDR_RTC = 0x51;    // PCF85063ATL
    static constexpr uint8_t ADDR_SHTC3 = 0x70;  // Sensirion SHTC3
    static constexpr uint8_t ADDR_AUDIO = 0x18;  // ES8311 (only reachable when PA_EN=LOW)
  };

  struct Sensors : detail::Defaults::Sensors {
    static constexpr uint8_t SHTC3_I2C_ADDRESS = I2CConfig::ADDR_SHTC3;  // 0x70
    // Leave at 0.0f by default (accurate after deep-sleep wakes; continuous-awake workloads may
    // override in project hal/board.hpp if PCB self-heating offset is desired).
    static constexpr float SHTC3_TEMP_OFFSET_C = 0.0f;
  };

  // ==========================================================================
  // Battery ADC (200k / 200k 1% 2:1 Divider: R38, R21)
  // ==========================================================================
  struct Battery : detail::Defaults::Battery {
    static constexpr gpio_num_t PIN_ADC = GPIO_NUM_4;  // BAT_ADC
    static constexpr adc_unit_t ADC_UNIT = ADC_UNIT_1;
    static constexpr adc_channel_t ADC_CHANNEL = ADC_CHANNEL_3;  // GPIO_NUM_4 on ESP32-S3
    static constexpr adc_atten_t ADC_ATTEN = ADC_ATTEN_DB_12;
    static constexpr float VOLTAGE_DIVIDER = 2.0f;  // R38=200k, R21=200k
    static constexpr float MEASUREMENT_OFFSET = 1.0f;
  };

  // ==========================================================================
  // Status LED (Dual-LED L2: green die on GPIO 3 active-LOW; red die is ETA6098 STAT)
  // ==========================================================================
  struct IndicatorLed : detail::Defaults::IndicatorLed {
    static constexpr gpio_num_t PIN_RGB = GPIO_NUM_NC;
    static constexpr gpio_num_t PIN_STATUS_LED = GPIO_NUM_3;  // LED_G (active-LOW)
    static constexpr bool STATUS_LED_ACTIVE_LOW = true;
  };

  // ==========================================================================
  // Optional Touch FPC Header (L1 — unpopulated on standard 1.54G non-touch SKU)
  // ==========================================================================
  struct Touch : detail::Defaults::Touch {
    static constexpr gpio_num_t PIN_RESET = GPIO_NUM_7;       // EPD_TP_RST (L1 header)
    static constexpr gpio_num_t PIN_INTERRUPT = GPIO_NUM_21;  // EPD_TP_INT (L1 header)
  };

  // ==========================================================================
  // Audio Subsystem (ES8311 DAC+ADC + NS4150B Mono Amp + MIC2 Analog MEMS)
  // NOTE: Assert Power::PIN_AUDIO_POWER (GPIO 42 LOW) before accessing ES8311 on I2C!
  // ==========================================================================
  struct Audio : detail::Defaults::Audio {
    static constexpr uint8_t I2S_PORT = I2S_NUM_0;
    static constexpr gpio_num_t PIN_MCLK = GPIO_NUM_14;      // I2S_MCLK
    static constexpr gpio_num_t PIN_BCK = GPIO_NUM_15;       // I2S_SCLK
    static constexpr gpio_num_t PIN_DATA_IN = GPIO_NUM_16;   // I2S_ASDOUT (ES8311 ADC)
    static constexpr gpio_num_t PIN_WS = GPIO_NUM_38;        // I2S_LRCK
    static constexpr gpio_num_t PIN_DATA_OUT = GPIO_NUM_45;  // I2S_DSDIN (ES8311 DAC)
    static constexpr gpio_num_t PIN_AMP_ENABLE =
        GPIO_NUM_46;  // PA_CTRL (NS4150B CTRL, active-HIGH)

    static constexpr uint8_t SPEAKER_I2C_ADDRESS = I2CConfig::ADDR_AUDIO;  // 0x18
    static constexpr uint8_t MIC_I2C_ADDRESS = I2CConfig::ADDR_AUDIO;      // 0x18 (ES8311 ADC)
    static constexpr bool SPEAKER_IS_STEREO = false;
    static constexpr bool MIC_IS_STEREO = false;
    // Analog MEMS mic (MIC2 -> MIC1P/MIC1N): 30 dB analog PGA + 18 dB ADC_SCALE (matches
    // Waveshare 07_Audio_Test tested range).
    static constexpr float MIC_DEFAULT_GAIN_DB = 48.0f;
    static constexpr int8_t MIC_DEFAULT_VOLUME_DB = 0;
  };

  // ==========================================================================
  // MicroSD (TF) Card Slot — 1-bit SDMMC (10k pull-ups on CMD & D0-D3; CS NC via R41)
  // ==========================================================================
  struct SdCard : detail::Defaults::SdCard {
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_39;  // SD_CLK
    static constexpr gpio_num_t PIN_MISO = GPIO_NUM_40;          // SD_MISO / D0
    static constexpr gpio_num_t PIN_MOSI = GPIO_NUM_41;          // SD_MOSI / CMD
    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_NC;   // R41 unpopulated (SDMMC 1-bit)

    static constexpr gpio_num_t PIN_CLK = PIN_SERIAL_CLOCK;
    static constexpr gpio_num_t PIN_D0 = PIN_MISO;
    static constexpr gpio_num_t PIN_CMD = PIN_MOSI;
    static constexpr uint8_t BUS_WIDTH = 1;
  };

  // ==========================================================================
  // USB & UART0 (Native USB-C on 19/20; UART0 broken out on J1 header)
  // ==========================================================================
  struct Usb : detail::Defaults::Usb {
    static constexpr gpio_num_t PIN_USB_DM = GPIO_NUM_19;   // U_N (22R R54)
    static constexpr gpio_num_t PIN_USB_DP = GPIO_NUM_20;   // U_P (22R R56)
    static constexpr gpio_num_t PIN_UART_TX = GPIO_NUM_43;  // U0TXD (J1)
    static constexpr gpio_num_t PIN_UART_RX = GPIO_NUM_44;  // U0RXD (J1)
  };

  // ==========================================================================
  // Expansion Header J1 (2x6 header: GP1, GP2, GP3, U_N, U_P, TXD, RXD, SDA, SCL, VSYS, 3V3, GND)
  // ==========================================================================
  struct HeaderJ1 {
    static constexpr gpio_num_t PIN_GP1 = GPIO_NUM_1;  // Free GPIO / ADC1_CH0
    static constexpr gpio_num_t PIN_GP2 = GPIO_NUM_2;  // Free GPIO / ADC1_CH1
    static constexpr gpio_num_t PIN_GP3 = GPIO_NUM_3;  // Shared with IndicatorLed::PIN_STATUS_LED
  };
};  // struct WaveshareEpaper154gV2

// ============================================================================
// Consolidated GPIO Pin-Map Verification (Waveshare ESP32-S3-ePaper-1.54G V2)
// ============================================================================
static_assert(GPIO_NUM_0 == WaveshareEpaper154gV2::System::PIN_BOOT);
static_assert(GPIO_NUM_1 == WaveshareEpaper154gV2::HeaderJ1::PIN_GP1);
static_assert(GPIO_NUM_2 == WaveshareEpaper154gV2::HeaderJ1::PIN_GP2);
static_assert(GPIO_NUM_3 == WaveshareEpaper154gV2::IndicatorLed::PIN_STATUS_LED);
static_assert(GPIO_NUM_4 == WaveshareEpaper154gV2::Battery::PIN_ADC);
static_assert(GPIO_NUM_5 == WaveshareEpaper154gV2::Power::PIN_RTC_INT);
static_assert(GPIO_NUM_6 == WaveshareEpaper154gV2::Power::PIN_EPD_POWER);
static_assert(GPIO_NUM_6 == WaveshareEpaper154gV2::Display::PIN_POWER_ENABLE);
static_assert(GPIO_NUM_7 == WaveshareEpaper154gV2::Touch::PIN_RESET);
static_assert(GPIO_NUM_8 == WaveshareEpaper154gV2::Display::PIN_BUSY);
static_assert(GPIO_NUM_9 == WaveshareEpaper154gV2::Display::PIN_RESET);
static_assert(GPIO_NUM_10 == WaveshareEpaper154gV2::Display::PIN_DATA_COMMAND);
static_assert(GPIO_NUM_11 == WaveshareEpaper154gV2::Display::PIN_CHIP_SELECT);
static_assert(GPIO_NUM_12 == WaveshareEpaper154gV2::SpiBus::PIN_SERIAL_CLOCK);
static_assert(GPIO_NUM_13 == WaveshareEpaper154gV2::SpiBus::PIN_MOSI);
static_assert(GPIO_NUM_14 == WaveshareEpaper154gV2::Audio::PIN_MCLK);
static_assert(GPIO_NUM_15 == WaveshareEpaper154gV2::Audio::PIN_BCK);
static_assert(GPIO_NUM_16 == WaveshareEpaper154gV2::Audio::PIN_DATA_IN);
static_assert(GPIO_NUM_17 == WaveshareEpaper154gV2::Power::PIN_VBAT_LATCH);
static_assert(GPIO_NUM_18 == WaveshareEpaper154gV2::Power::PIN_PWR_BUTTON);
static_assert(GPIO_NUM_19 == WaveshareEpaper154gV2::Usb::PIN_USB_DM);
static_assert(GPIO_NUM_20 == WaveshareEpaper154gV2::Usb::PIN_USB_DP);
static_assert(GPIO_NUM_21 == WaveshareEpaper154gV2::Touch::PIN_INTERRUPT);

// GPIO 22-25 do not exist on ESP32-S3; GPIO 26-32 are internal QSPI Flash (8 MB);
// GPIO 33-37 are internal Octal PSRAM (8 MB, ESP32-S3-PICO-1-N8R8).

static_assert(GPIO_NUM_38 == WaveshareEpaper154gV2::Audio::PIN_WS);
static_assert(GPIO_NUM_39 == WaveshareEpaper154gV2::SdCard::PIN_CLK);
static_assert(GPIO_NUM_40 == WaveshareEpaper154gV2::SdCard::PIN_D0);
static_assert(GPIO_NUM_41 == WaveshareEpaper154gV2::SdCard::PIN_CMD);
static_assert(GPIO_NUM_42 == WaveshareEpaper154gV2::Power::PIN_AUDIO_POWER);
static_assert(GPIO_NUM_43 == WaveshareEpaper154gV2::Usb::PIN_UART_TX);
static_assert(GPIO_NUM_44 == WaveshareEpaper154gV2::Usb::PIN_UART_RX);
static_assert(GPIO_NUM_45 == WaveshareEpaper154gV2::Audio::PIN_DATA_OUT);
static_assert(GPIO_NUM_46 == WaveshareEpaper154gV2::Audio::PIN_AMP_ENABLE);
static_assert(GPIO_NUM_47 == WaveshareEpaper154gV2::I2CConfig::PIN_SDA);
static_assert(GPIO_NUM_48 == WaveshareEpaper154gV2::I2CConfig::PIN_SCL);

}  // namespace halpp::boards
