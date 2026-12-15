#pragma once

/**
 * @file waveshare_knob_18.hpp
 * @brief Board configuration preset for Waveshare ESP32-S3-Knob-Touch-LCD-1.8 (ESP32-S3 side).
 *
 * Wiki: https://www.waveshare.com/wiki/ESP32-S3-Knob-Touch-LCD-1.8
 *
 * Dual-MCU board housing an ESP32-S3R8 (16MB QSPI Flash, 8MB OPI PSRAM) and an auxiliary
 * ESP32-U4WDH for Classic Bluetooth audio (see waveshare_knob_18_aux.hpp and waveshare_knob_18.md).
 * This preset covers the ESP32-S3R8 only:
 *   - 1.8" 360x360 round QSPI LCD (ST77916; reuses st77916_waveshare_360x360_config)
 *   - CST816S capacitive touch (I2C 0x15, direct GPIO reset & interrupt — no EXIO chip)
 *   - Alps Alpine SSCM110100 bidirectional rotary switch (EC1_A / EC1_B — NOT quadrature!)
 *   - TI DRV2605L haptic driver (I2C 0x5A, driving an LRA actuator; EN=3V3, TRIG=GND)
 *   - TI PCM5100A stereo I2S DAC behind a CH445P mux controlled by GPIO 0 (I2S_SWITCH_IN)
 *   - MSM261D4030H1CPM PDM digital microphone (mono L, requires I2S_NUM_0 PDM RX)
 *   - 4-bit SDMMC TF card slot (external 10K pull-ups on CMD & D0-D3)
 *   - 2:1 battery/supply voltage divider on GPIO 1 (ADC1_CH0)
 *   - Inter-MCU UART link to the auxiliary ESP32-U4WDH (TX=38, RX=48)
 *
 * Optional managed-component drivers (esp_lcd_st77916, esp_lcd_touch_cst816s) are guarded
 * with __has_include so projects only need to require the peripherals they actually use.
 */

#include "halpp/config_defaults.hpp"

#if __has_include(<esp_lcd_st77916.h>)
#include <esp_lcd_st77916.h>
#include "halpp/display/vendors/st77916.hpp"
#endif

#if __has_include(<esp_lcd_touch_cst816s.h>)
#include <esp_lcd_touch_cst816s.h>
#endif

namespace halpp::boards {

struct WaveshareKnob18 : detail::Defaults {
  struct System : detail::Defaults::System {
    // Boot strapping pin (10K external pull-up R58). Also routed to U18 CH445P I2S_SWITCH_IN
    // after boot (drive HIGH so the ESP32-S3 owns the PCM5100A DAC; LOW selects the ESP32-U4WDH).
    static constexpr gpio_num_t PIN_BOOT = GPIO_NUM_0;
  };

  struct SpiBus : detail::Defaults::SpiBus {
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_13;  // LCD_QSPI_SCL

    // QSPI Data Lanes
    static constexpr gpio_num_t PIN_QSPI_SDA_0 = GPIO_NUM_15;  // LCD_QSPI_D0
    static constexpr gpio_num_t PIN_QSPI_SDA_1 = GPIO_NUM_16;  // LCD_QSPI_D1
    static constexpr gpio_num_t PIN_QSPI_SDA_2 = GPIO_NUM_17;  // LCD_QSPI_D2
    static constexpr gpio_num_t PIN_QSPI_SDA_3 = GPIO_NUM_18;  // LCD_QSPI_D3
  };

  struct Usb : detail::Defaults::Usb {
    static constexpr gpio_num_t PIN_USB_DM = GPIO_NUM_19;   // Native USB D-
    static constexpr gpio_num_t PIN_USB_DP = GPIO_NUM_20;   // Native USB D+
    static constexpr gpio_num_t PIN_UART_TX = GPIO_NUM_43;  // U0TXD
    static constexpr gpio_num_t PIN_UART_RX = GPIO_NUM_44;  // U0RXD
  };

  // ==========================================================================
  // Inter-MCU UART Link to Auxiliary ESP32-U4WDH (Classic Bluetooth Audio)
  // ==========================================================================
  struct PeerUart {
    static constexpr gpio_num_t PIN_TX = GPIO_NUM_38;  // ESP32S3_TX -> ESP32 RX
    static constexpr gpio_num_t PIN_RX = GPIO_NUM_48;  // ESP32S3_RX <- ESP32 TX
  };

  // ==========================================================================
  // I2C Bus Configuration (Shared by CST816S Touch & DRV2605L Haptics)
  // External 5.1K pull-ups (R5, R6) on board.
  // ==========================================================================
  struct I2CConfig : detail::Defaults::I2CConfig {
    static constexpr gpio_num_t PIN_SDA = GPIO_NUM_11;  // TP_SDA / HAPTIC_SDA
    static constexpr gpio_num_t PIN_SCL = GPIO_NUM_12;  // TP_SCL / HAPTIC_SCL

    // Onboard Device Addresses
    static constexpr uint8_t ADDR_TOUCH = 0x15;   // CST816S
    static constexpr uint8_t ADDR_HAPTIC = 0x5A;  // TI DRV2605L
  };

  // ==========================================================================
  // Battery / Supply Voltage ADC (10K / 10K 2:1 Divider: R62, R63)
  // ==========================================================================
  struct Battery : detail::Defaults::Battery {
    static constexpr gpio_num_t PIN_ADC = GPIO_NUM_1;  // BATT_ADC
    static constexpr adc_unit_t ADC_UNIT = ADC_UNIT_1;
    static constexpr adc_channel_t ADC_CHANNEL = ADC_CHANNEL_0;  // GPIO_NUM_1 on ESP32-S3
    static constexpr adc_atten_t ADC_ATTEN = ADC_ATTEN_DB_12;
    static constexpr float VOLTAGE_DIVIDER = 2.0f;     // R62=10K, R63=10K
    static constexpr float MEASUREMENT_OFFSET = 1.0f;  // Calibrate per unit if needed
  };

  // ==========================================================================
  // 1.8" 360x360 Round QSPI Display (ST77916)
  // Note: Waveshare's demo drives this with esp_lcd_sh8601, but the panel init
  // command array is byte-for-byte identical to the ST77916 360x360 table.
  // LCD_TE (connector pin 23) is not wired to any ESP32-S3 GPIO.
  // Backlight is active-HIGH via Q1 (AO3400A N-ch MOSFET, 10K pulldown R4).
  // ==========================================================================
  struct Display : detail::Defaults::Display {
    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_14;    // LCD_QSPI_CS
    static constexpr gpio_num_t PIN_RESET = GPIO_NUM_21;          // Direct GPIO LCD_RST
    static constexpr gpio_num_t PIN_BACKLIGHT_PWM = GPIO_NUM_47;  // LCD_BLK (AO3400A gate)
    static constexpr uint8_t LCD_COMMAND_BITS = 32;

    static constexpr uint16_t WIDTH = 360;
    static constexpr uint16_t HEIGHT = 360;
    static constexpr uint8_t BACKLIGHT_DEFAULT = 90;

    static constexpr bool MIRROR_X = true;
    static constexpr bool MIRROR_Y = true;
    
#if __has_include(<esp_lcd_st77916.h>)
    static constexpr auto NEW_PANEL_FUNC = esp_lcd_new_panel_st77916;
    static constexpr const void* VENDOR_CONFIG = &display::vendors::st77916_waveshare_360x360_config;
    static constexpr auto SET_IDLE_MODE_FUNC = display::vendors::st77916_qspi_set_idle_mode;
    static constexpr auto SET_SLEEP_FUNC = display::vendors::st77916_qspi_set_sleep;
#endif
    static constexpr bool SKIP_RESET = false;  // Direct GPIO reset on GPIO_NUM_21
    static constexpr bool INVERT_COLORS = true;
  };

  struct lvgl : detail::Defaults::lvgl {
    static constexpr uint32_t BUFFER_FRACTION = 10;
    static constexpr bool USE_RGB565_SWAPPED = true;
  };

  // ==========================================================================
  // Capacitive Touch (CST816S, direct GPIO reset & interrupt)
  // ==========================================================================
  struct Touch : detail::Defaults::Touch {
    static constexpr uint8_t I2C_ADDRESS = I2CConfig::ADDR_TOUCH;  // 0x15
    static constexpr gpio_num_t PIN_INTERRUPT = GPIO_NUM_9;        // TP_INT
    static constexpr gpio_num_t PIN_RESET = GPIO_NUM_10;           // TP_RST (direct GPIO)
#if __has_include(<esp_lcd_touch_cst816s.h>)
    static constexpr auto NEW_TOUCH_FUNC = esp_lcd_touch_new_i2c_cst816s;
#endif
  };

  // ==========================================================================
  // Rotary Knob — Alps Alpine SSCM110100 Bidirectional Switch (SW2)
  // NOTE: This is NOT a quadrature (Gray-code) encoder! It has two independent
  // active-low momentary contacts (external 10K pull-ups R59, R60):
  //   - CW / right rotation pulses PIN_A (EC1_A, GPIO 8) LOW
  //   - CCW / left rotation pulses PIN_B (EC1_B, GPIO 7) LOW
  // TODO(halpp): Add an interrupt-driven halpp::gpio::BidiSwitchKnob module
  // (avoiding the demo's 3ms polling esp_timer so light sleep still works).
  // ==========================================================================
  struct Knob {
    static constexpr gpio_num_t PIN_A = GPIO_NUM_8;  // EC1_A (CW / right pulse, active-low)
    static constexpr gpio_num_t PIN_B = GPIO_NUM_7;  // EC1_B (CCW / left pulse, active-low)
    static constexpr bool IS_BIDIRECTIONAL_SWITCH = true;
  };

  // ==========================================================================
  // Haptic Motor Driver — TI DRV2605L (U13) driving an LRA Actuator (PP1/PP2)
  // Hardware notes:
  //   - Shared I2C bus (SDA=11, SCL=12), 7-bit address 0x5A
  //   - HAPTIC_EN is hardwired to 3V3 (use I2C MODE standby bit for sleep)
  //   - HAPTIC_TRIG is hardwired to GND (use internal I2C trigger / GO register)
  //   - Actuator is an LRA (LRA_P / LRA_N): configure FEEDBACK_CONTROL bit 7
  //     (N_ERM_LRA = 1) and Library 6 (LRA) rather than ERM Library 5.
  // TODO(halpp): Implement halpp::haptics::Drv2605 on top of I2CDevice + DefaultInstance.
  // ==========================================================================
  struct Haptics {
    static constexpr uint8_t I2C_ADDRESS = I2CConfig::ADDR_HAPTIC;  // 0x5A
    static constexpr bool IS_LRA = true;
  };

  // ==========================================================================
  // MicroSD (TF) Card Slot — 4-bit SDMMC (External 10K pull-ups R10, R46-R49)
  // ==========================================================================
  struct SdCard : detail::Defaults::SdCard {
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_4;  // SDMMC_SCK
    static constexpr gpio_num_t PIN_MOSI = GPIO_NUM_3;          // SDMMC_CMD
    static constexpr gpio_num_t PIN_MISO = GPIO_NUM_5;          // SDMMC_D0
    static constexpr gpio_num_t PIN_DATA1 = GPIO_NUM_6;         // SDMMC_D1
    static constexpr gpio_num_t PIN_DATA2 = GPIO_NUM_42;        // SDMMC_D2
    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_2;   // SDMMC_D3

    // SDMMC-friendly aliases
    static constexpr gpio_num_t PIN_CLK = PIN_SERIAL_CLOCK;
    static constexpr gpio_num_t PIN_CMD = PIN_MOSI;
    static constexpr gpio_num_t PIN_D0 = PIN_MISO;
    static constexpr gpio_num_t PIN_D1 = PIN_DATA1;
    static constexpr gpio_num_t PIN_D2 = PIN_DATA2;
    static constexpr gpio_num_t PIN_D3 = PIN_CHIP_SELECT;
    static constexpr uint8_t BUS_WIDTH = 4;
  };

  // ==========================================================================
  // Audio Subsystem:
  //   - TX: TI PCM5100A stereo I2S DAC (no MCLK — SCK=GND uses internal PLL;
  //         no I2C control). Routed through U18 CH445P mux controlled by
  //         PIN_I2S_MUX (GPIO 0: HIGH = S3, LOW = aux ESP32-U4WDH).
  //         NOTE: PCM5100A pin 17 (XSMT, active-LOW soft mute) is controlled by
  //         the auxiliary ESP32-U4WDH on GPIO 32 (must be HIGH to unmute!).
  //   - RX: MSM261D4030H1CPM PDM digital mic (L/R=GND = mono Left).
  //         NOTE: On ESP32-S3, PDM RX is only supported on I2S_NUM_0, so when
  //         using both DAC and mic simultaneously, run PDM RX on I2S_NUM_0 and
  //         STD TX on I2S_NUM_1!
  // ==========================================================================
  struct Audio : detail::Defaults::Audio {
    static constexpr uint8_t I2S_PORT = I2S_NUM_1;      // STD TX -> PCM5100A (leaves I2S_NUM_0 for PDM RX)
    static constexpr uint8_t PDM_RX_PORT = I2S_NUM_0;   // ESP32-S3 hardware requirement for PDM RX
    static constexpr gpio_num_t PIN_I2S_MUX = GPIO_NUM_0;  // CH445P IN: HIGH=ESP32-S3, LOW=ESP32

    static constexpr gpio_num_t PIN_AMP_ENABLE = GPIO_NUM_NC;  // PCM5100A XSMT is wired to aux ESP32 GPIO 32!
    static constexpr gpio_num_t PIN_MCLK = GPIO_NUM_NC;        // PCM5100A SCK tied to GND (internal PLL)
    static constexpr gpio_num_t PIN_BCK = GPIO_NUM_39;         // S3_I2S_DAC_BCK
    static constexpr gpio_num_t PIN_WS = GPIO_NUM_40;          // S3_I2S_DAC_LRCK/WS
    static constexpr gpio_num_t PIN_DATA_OUT = GPIO_NUM_41;    // S3_I2S_DAC_DIN
    static constexpr gpio_num_t PIN_DATA_IN = GPIO_NUM_NC;     // Mic is PDM, not I2S STD

    // PDM Digital Microphone (MSM261D4030H1CPM, L/R tied to GND = mono Left)
    static constexpr gpio_num_t PIN_PDM_CLK = GPIO_NUM_45;   // PDM_MIC_SCK
    static constexpr gpio_num_t PIN_PDM_DATA = GPIO_NUM_46;  // PDM_MIC_DATA
    static constexpr i2s_slot_mode_t MIC_SLOT_MODE = I2S_SLOT_MODE_MONO;
    static constexpr bool MIC_IS_STEREO = false;
  };
};  // struct WaveshareKnob18

// ============================================================================
// Consolidated GPIO Pin-Map Verification (Waveshare ESP32-S3-Knob-Touch-LCD-1.8)
// ============================================================================
static_assert(GPIO_NUM_0 == WaveshareKnob18::System::PIN_BOOT);
static_assert(GPIO_NUM_0 == WaveshareKnob18::Audio::PIN_I2S_MUX);  // CH445P I2S_SWITCH_IN
static_assert(GPIO_NUM_1 == WaveshareKnob18::Battery::PIN_ADC);    // BATT_ADC (ADC1_CH0)
static_assert(GPIO_NUM_2 == WaveshareKnob18::SdCard::PIN_D3);
static_assert(GPIO_NUM_3 == WaveshareKnob18::SdCard::PIN_CMD);
static_assert(GPIO_NUM_4 == WaveshareKnob18::SdCard::PIN_CLK);
static_assert(GPIO_NUM_5 == WaveshareKnob18::SdCard::PIN_D0);
static_assert(GPIO_NUM_6 == WaveshareKnob18::SdCard::PIN_D1);
static_assert(GPIO_NUM_7 == WaveshareKnob18::Knob::PIN_B);         // EC1_B (CCW)
static_assert(GPIO_NUM_8 == WaveshareKnob18::Knob::PIN_A);         // EC1_A (CW)
static_assert(GPIO_NUM_9 == WaveshareKnob18::Touch::PIN_INTERRUPT);
static_assert(GPIO_NUM_10 == WaveshareKnob18::Touch::PIN_RESET);
static_assert(GPIO_NUM_11 == WaveshareKnob18::I2CConfig::PIN_SDA);
static_assert(GPIO_NUM_12 == WaveshareKnob18::I2CConfig::PIN_SCL);
static_assert(GPIO_NUM_13 == WaveshareKnob18::SpiBus::PIN_SERIAL_CLOCK);
static_assert(GPIO_NUM_14 == WaveshareKnob18::Display::PIN_CHIP_SELECT);
static_assert(GPIO_NUM_15 == WaveshareKnob18::SpiBus::PIN_QSPI_SDA_0);
static_assert(GPIO_NUM_16 == WaveshareKnob18::SpiBus::PIN_QSPI_SDA_1);
static_assert(GPIO_NUM_17 == WaveshareKnob18::SpiBus::PIN_QSPI_SDA_2);
static_assert(GPIO_NUM_18 == WaveshareKnob18::SpiBus::PIN_QSPI_SDA_3);
static_assert(GPIO_NUM_19 == WaveshareKnob18::Usb::PIN_USB_DM);
static_assert(GPIO_NUM_20 == WaveshareKnob18::Usb::PIN_USB_DP);
static_assert(GPIO_NUM_21 == WaveshareKnob18::Display::PIN_RESET);

// GPIO 22-25 do not exist on ESP32-S3; GPIO 26-32 are internal QSPI Flash (W25Q128JVPIQ);
// GPIO 33-37 are internal Octal PSRAM (ESP32-S3R8).

static_assert(GPIO_NUM_38 == WaveshareKnob18::PeerUart::PIN_TX);
static_assert(GPIO_NUM_39 == WaveshareKnob18::Audio::PIN_BCK);
static_assert(GPIO_NUM_40 == WaveshareKnob18::Audio::PIN_WS);
static_assert(GPIO_NUM_41 == WaveshareKnob18::Audio::PIN_DATA_OUT);
static_assert(GPIO_NUM_42 == WaveshareKnob18::SdCard::PIN_D2);
static_assert(GPIO_NUM_43 == WaveshareKnob18::Usb::PIN_UART_TX);
static_assert(GPIO_NUM_44 == WaveshareKnob18::Usb::PIN_UART_RX);
static_assert(GPIO_NUM_45 == WaveshareKnob18::Audio::PIN_PDM_CLK);
static_assert(GPIO_NUM_46 == WaveshareKnob18::Audio::PIN_PDM_DATA);
static_assert(GPIO_NUM_47 == WaveshareKnob18::Display::PIN_BACKLIGHT_PWM);
static_assert(GPIO_NUM_48 == WaveshareKnob18::PeerUart::PIN_RX);

}  // namespace halpp::boards
