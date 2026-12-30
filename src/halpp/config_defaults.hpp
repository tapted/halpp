#pragma once

#include <cstddef>
#include <cstdint>
#include <driver/i2s_types.h>
#include <esp_lcd_panel_dev.h>
#include <esp_lcd_types.h>
#include <hal/adc_types.h>
#include <hal/i2s_types.h>
#include <hal/ledc_types.h>
#include <hal/spi_types.h>
#include <soc/gpio_num.h>

// For the headers above, REQUIRES "esp_driver_i2s", "esp_driver_ledc", "esp_lcd"

typedef struct esp_io_expander_s esp_io_expander_t;
typedef esp_io_expander_t* esp_io_expander_handle_t;
typedef struct i2c_master_bus_t* i2c_master_bus_handle_t;

namespace halpp {
class Display;
class GenericDisplay;
}  // namespace halpp

namespace halpp::detail {

esp_err_t not_supported_new_panel_func(const esp_lcd_panel_io_handle_t io,
                                       const esp_lcd_panel_dev_config_t* panel_dev_config,
                                       esp_lcd_panel_handle_t* ret_panel);
void draw_default_boot_logo(halpp::Display& display);

esp_err_t not_supported_io_expander_func(i2c_master_bus_handle_t i2c_bus, uint32_t dev_addr,
                                         esp_io_expander_handle_t* handle_ret);

struct SharedDefaults {
  struct System {
    static constexpr gpio_num_t PIN_BOOT = GPIO_NUM_0;  // Boot mode control strapping pin
  };
  struct Power {
    static constexpr gpio_num_t PIN_VBAT_LATCH = GPIO_NUM_NC;   // Soft-power VBAT latch MOSFET
    static constexpr bool VBAT_LATCH_ACTIVE_HIGH = true;
    static constexpr gpio_num_t PIN_PWR_BUTTON = GPIO_NUM_NC;   // Dedicated power button input
    static constexpr bool PWR_BUTTON_ACTIVE_LOW = true;
    static constexpr gpio_num_t PIN_EPD_POWER = GPIO_NUM_NC;    // Switchable e-Paper 3V3 rail
    static constexpr bool EPD_POWER_ACTIVE_LOW = true;
    static constexpr gpio_num_t PIN_AUDIO_POWER = GPIO_NUM_NC;  // Switchable audio 3V3/PAVCC rail
    static constexpr bool AUDIO_POWER_ACTIVE_LOW = true;
    static constexpr gpio_num_t PIN_RTC_INT = GPIO_NUM_NC;      // External RTC alarm interrupt pin
  };
  struct SpiBus {
    static constexpr spi_host_device_t SPI_HOST = SPI2_HOST;
    static constexpr uint32_t SPI_CLK_WRITE_HZ = 80 * 1000 * 1000;  // 80MHz for write

    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_NC;  // Serial Clock (SCK)

    // Serial Interface Data
    static constexpr gpio_num_t PIN_MOSI = GPIO_NUM_NC;  // Master Out Slave In (MOSI)
    static constexpr gpio_num_t PIN_MISO = GPIO_NUM_NC;  // Master In Slave Out (MISO)

    // QSPI Data Lanes
    static constexpr gpio_num_t PIN_QSPI_SDA_0 = GPIO_NUM_NC;
    static constexpr gpio_num_t PIN_QSPI_SDA_1 = GPIO_NUM_NC;  // Strapping pin: VDD_SPI voltage
    static constexpr gpio_num_t PIN_QSPI_SDA_2 = GPIO_NUM_NC;
    static constexpr gpio_num_t PIN_QSPI_SDA_3 = GPIO_NUM_NC;
  };
  struct Usb {
    static constexpr gpio_num_t PIN_USB_DM = GPIO_NUM_NC;   // "Native" USB D- (Data Minus)
    static constexpr gpio_num_t PIN_USB_DP = GPIO_NUM_NC;   // "Native" USB D+ (Data Plus)
    static constexpr gpio_num_t PIN_UART_TX = GPIO_NUM_NC;  // USB-UART TX (to PC)
    static constexpr gpio_num_t PIN_UART_RX = GPIO_NUM_NC;  // USB-UART RX (from PC)
  };
  struct I2CConfig {
    static constexpr gpio_num_t PIN_SDA = GPIO_NUM_NC;
    static constexpr gpio_num_t PIN_SCL = GPIO_NUM_NC;

    static constexpr uint8_t BUS_NUM = 0;          // I2C_NUM_0
    static constexpr uint32_t CLK_SPEED = 400000;  // 400kHz standard
    static constexpr uint32_t TIMEOUT_MS = 1000;   // Transaction timeout
    static constexpr bool ENABLE_PULLUP = true;
    static constexpr uint32_t SCL_WAIT_US = 0;  // 0 = use default
  };
  struct Exio {
    static constexpr auto NEW_EXIO_FUNC = not_supported_io_expander_func;
    static constexpr uint8_t I2C_ADDRESS = 0x20;  // Default I2C address for TCA9554
  };
  struct Battery {
    static constexpr adc_unit_t ADC_UNIT = ADC_UNIT_1;
    static constexpr adc_channel_t ADC_CHANNEL = ADC_CHANNEL_7;
    static constexpr adc_atten_t ADC_ATTEN = ADC_ATTEN_DB_12;
    static constexpr float VOLTAGE_DIVIDER = 3.0f;
    static constexpr float MEASUREMENT_OFFSET = 1.0f;
  };
  struct Display {
    using DisplayType = halpp::GenericDisplay;
    static constexpr uint16_t WIDTH = 128;
    static constexpr uint16_t HEIGHT = 64;

    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_NC;     // SPI Chip Select (CS)
    static constexpr gpio_num_t PIN_TEARING_EFFECT = GPIO_NUM_NC;  // Tearing Effect (TE)
    static constexpr gpio_num_t PIN_DATA_COMMAND = GPIO_NUM_NC;    // Data/Command (DC)
    static constexpr gpio_num_t PIN_RESET = GPIO_NUM_NC;           // Reset (RST)
    static constexpr gpio_num_t PIN_BUSY = GPIO_NUM_NC;            // e-Paper BUSY status pin
    static constexpr bool BUSY_ACTIVE_LOW = true;                  // true = LOW while panel is busy
    static constexpr gpio_num_t PIN_POWER_ENABLE = GPIO_NUM_NC;    // Optional panel power rail MOSFET
    static constexpr bool POWER_ENABLE_ACTIVE_LOW = true;          // true = LOW enables panel power
    static constexpr uint32_t PIN_MASK_RESET = 0;                  // EXIO reset pin bitmask
    static constexpr gpio_num_t PIN_BACKLIGHT_PWM = GPIO_NUM_NC;   // Backlight PWM control

    static constexpr uint8_t I2C_ADDRESS = 0x00;  // Set to init an i2c display e.g. 0x3C (SSD1306)
    static constexpr uint8_t I2C_CONTROL_PHASE_BYTES = 1;  // 1 byte for SSD1306
    static constexpr uint8_t I2C_DC_BIT_OFFSET = 6;

    static constexpr uint8_t LCD_COMMAND_BITS = 8;
    static constexpr uint8_t LCD_PARAM_BITS = 8;

    static constexpr uint8_t BITS_PER_PIXEL = 16;
    static constexpr lcd_rgb_element_order_t RGB_ELEMENT_ORDER = LCD_RGB_ELEMENT_ORDER_RGB;
    static constexpr lcd_rgb_data_endian_t DATA_ENDIAN = LCD_RGB_DATA_ENDIAN_BIG;
    static constexpr auto NEW_PANEL_FUNC = not_supported_new_panel_func;
    static constexpr auto BOOT_LOGO_FUNC = draw_default_boot_logo;
    static constexpr const void* VENDOR_CONFIG = nullptr;  // Vendor-specific configuration, if needed
    // Optional vendor hooks for MIPI DCS Idle Mode (IDMON/IDMOFF) and panel sleep (DISPOFF+SLPIN /
    // SLPOUT+DISPON) when the underlying esp_lcd driver does not implement them.
    static constexpr std::nullptr_t SET_IDLE_MODE_FUNC = nullptr;
    static constexpr std::nullptr_t SET_SLEEP_FUNC = nullptr;

    // Skip hardware reset during initialization (e.g., if reset is done via EXIO, not GPIO).
    static constexpr bool SKIP_RESET = false;
    static constexpr bool INVERT_COLORS = false;  // Invert colors (e.g. for OLEDs - white on black)
    static constexpr bool SWAP_XY = false;        // Swap X/Y for portrait vs landscape
    static constexpr bool MIRROR_X = false;       // Mirror X axis (horizontal flip)
    static constexpr bool MIRROR_Y = false;       // Mirror Y axis (vertical flip)
    static constexpr uint16_t X_GAP = 0;          // Horizontal gap (offset)
    static constexpr uint16_t Y_GAP = 0;          // Vertical gap (offset)

    enum class ClockSource { AUTO, PLL /* c6 only */, RTC, XTAL };
    static constexpr ClockSource BACKLIGHT_CLOCK_SOURCE = ClockSource::RTC;
    static constexpr uint32_t BACKLIGHT_LEDC_FREQ = 20000;  // 17.5MHz (RTC) / 875.0

    static constexpr ledc_channel_t BACKLIGHT_LEDC_CHANNEL = LEDC_CHANNEL_0;
    static constexpr ledc_timer_t BACKLIGHT_LEDC_TIMER = LEDC_TIMER_0;
    static constexpr uint8_t BACKLIGHT_DEFAULT = 30;  // Backlight level set on boot (0-100)
    static constexpr uint8_t BACKLIGHT_MAX = 100;     // Max backlight level (0-100)
  };
  struct Touch {
    static constexpr uint8_t I2C_ADDRESS = 0x15;               // Default I2C address for CST816S
    static constexpr gpio_num_t PIN_INTERRUPT = GPIO_NUM_NC;   // Touch interrupt pin
    static constexpr gpio_num_t PIN_RESET = GPIO_NUM_NC;       // Direct GPIO touch reset pin
    static constexpr uint32_t PIN_MASK_RESET = 0;              // EXIO reset pin bitmask
    static constexpr std::nullptr_t NEW_TOUCH_FUNC = nullptr;  // Override with esp_lcd_touch_new_i2c_*
  };
  struct Display7Seg {
    static constexpr uint8_t I2C_ADDRESS = 0x70;  // Default I2C address for HT16K33
  };
  struct lvgl {
    static constexpr bool DOUBLE_BUFFERED = true;   // Use two buffers for LVGL rendering
    static constexpr uint32_t BUFFER_FRACTION = 1;  // Buffer size = screen_pixels / buffer_fraction
    static constexpr bool USE_PSRAM_BUFFER = false;  // Allocate LVGL draw buffer in PSRAM (e-Paper)

    // Emulates LV_COLOR_FORMAT_RGB565_SWAPPED when flushing the display by swapping bytes.
    static constexpr bool USE_RGB565_SWAPPED = false;

    static constexpr bool USE_MAIN_LOOP = true;  // Use espbase main_loop, not a freertos task.
    static constexpr uint32_t TASK_STACK_SIZE = 8192;  // LVGL freertos task stack size
    static constexpr uint32_t TASK_PRIORITY = 5;       // LVGL freertos task priority
    static constexpr uint8_t TASK_CORE_ID = 0;         // LVGL freertos task core affinity
  };
  struct Buzzer {
    static constexpr gpio_num_t PIN_PWM = GPIO_NUM_NC;  // PWM output for passive buzzer
    static constexpr ledc_channel_t LEDC_CHANNEL = LEDC_CHANNEL_1;
    static constexpr ledc_timer_t LEDC_TIMER = LEDC_TIMER_1;
  };
  struct IndicatorLed {
    static constexpr gpio_num_t PIN_RGB = GPIO_NUM_NC;         // Addressable RGB LED strip data pin
    static constexpr gpio_num_t PIN_STATUS_LED = GPIO_NUM_NC;  // Single-color GPIO status LED
    static constexpr bool STATUS_LED_ACTIVE_LOW = true;
  };
  struct Sensors {
    static constexpr uint8_t SHTC3_I2C_ADDRESS = 0x70;    // Sensirion SHTC3 fixed 7-bit address
    static constexpr float SHTC3_TEMP_OFFSET_C = 0.0f;    // Optional PCB self-heating offset (°C)
  };
  struct Knob {
    static constexpr gpio_num_t PIN_A = GPIO_NUM_NC;  // CW / right pulse (bidirectional switch)
    static constexpr gpio_num_t PIN_B = GPIO_NUM_NC;  // CCW / left pulse (bidirectional switch)
    static constexpr bool IS_BIDIRECTIONAL_SWITCH = false;
    static constexpr bool ACTIVE_LOW = true;
    static constexpr gpio_pull_mode_t PULL_MODE = GPIO_FLOATING;
    static constexpr uint32_t DEBOUNCE_US = 5000;  // 5 ms (Alps SSCM110100 chatter <= 5 ms)
    // Ignore opposite-contact pulses beginning within this window after a counted detent released
    // (rejects detent-spring snap-back ghosts; a human direction reversal takes far longer).
    static constexpr uint32_t REVERSE_LOCKOUT_US = 20000;
  };
  struct Haptics {
    static constexpr bool PRESENT = false;
    static constexpr uint8_t I2C_ADDRESS = 0x5A;  // TI DRV2605 / DRV2605L (fixed 7-bit address)
    static constexpr uint32_t I2C_FREQ_HZ = 400000;
    static constexpr gpio_num_t PIN_ENABLE = GPIO_NUM_NC;  // Optional EN pin (NC if wired to 3V3)
    static constexpr bool IS_LRA = false;                  // true = LRA, false = ERM
  };
  struct SdCard {
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_NC;  // SD Clock
    static constexpr gpio_num_t PIN_MISO = GPIO_NUM_NC;  // SD Serial Data (Master In Slave Out) D0
    static constexpr gpio_num_t PIN_MOSI = GPIO_NUM_NC;  // SD Serial Command (Master Out Slave In)
    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_NC;  // SD Chip Select
    static constexpr gpio_num_t PIN_DATA1 = GPIO_NUM_NC;        // SD Data Line 1 (D1)
    static constexpr gpio_num_t PIN_DATA2 = GPIO_NUM_NC;        // SD Data Line 2 (D2)
  };
  struct Audio {
    static constexpr uint32_t SAMPLE_RATE = 48000;  // Default sample rate for I2S
    static constexpr uint32_t MIC_SAMPLE_RATE = SAMPLE_RATE;

    static constexpr uint8_t DEFAULT_VOLUME = 70;              // Default volume percentage (0-100)
    static constexpr gpio_num_t PIN_AMP_ENABLE = GPIO_NUM_NC;  // GPIO to enable the amplifier

    static constexpr float MIC_DEFAULT_GAIN_DB = 24.0f;  // Matches ES7210_MIC_GAIN_24DB
    static constexpr int8_t MIC_DEFAULT_VOLUME_DB = 0;   // Matches es7210_config_volume(..., 32

    static constexpr gpio_num_t PIN_DATA_IN = GPIO_NUM_NC;   // I2S Data In (from Mic)
    static constexpr gpio_num_t PIN_DATA_OUT = GPIO_NUM_NC;  // I2S Data Out (to Speaker)
    static constexpr gpio_num_t PIN_BCK = GPIO_NUM_NC;       // I2S Bit Clock
    static constexpr gpio_num_t PIN_WS = GPIO_NUM_NC;        // I2S Word Select (LRCK)
    static constexpr gpio_num_t PIN_MCLK = GPIO_NUM_NC;      // I2S Master Clock (MCLK)

    static constexpr uint8_t I2S_PORT = I2S_NUM_0;  // I2S port number
    static constexpr uint8_t PDM_RX_PORT = I2S_NUM_0;  // I2S port for PDM RX (must be I2S_NUM_0 on ESP32-S3)
    static constexpr gpio_num_t PIN_PDM_CLK = GPIO_NUM_NC;   // PDM Mic Clock
    static constexpr gpio_num_t PIN_PDM_DATA = GPIO_NUM_NC;  // PDM Mic Data
    static constexpr gpio_num_t PIN_I2S_MUX = GPIO_NUM_NC;   // Optional external I2S mux select (HIGH = this MCU)

    static constexpr i2s_data_bit_width_t BITS_PER_SAMPLE = I2S_DATA_BIT_WIDTH_16BIT;
    static constexpr i2s_data_bit_width_t MIC_BITS_PER_SAMPLE = BITS_PER_SAMPLE;

    static constexpr uint8_t SPEAKER_I2C_ADDRESS = 0x18;  // Default I2C address for ES8311
    static constexpr uint8_t MIC_I2C_ADDRESS = 0x40;      // Default I2C address for ES7210

    // Independent speaker and mic channel counts; I2S TX/RX slot modes are derived from these
    // automatically (in full-duplex TDM mode, TX_SLOT_BIT_WIDTH matches BCLK even when
    // SPEAKER_IS_STEREO is false).
    static constexpr bool SPEAKER_IS_STEREO = true;
    static constexpr bool MIC_IS_STEREO = true;
    static constexpr uint8_t MAX_MIXER_STREAMS = 4;

    // Shared clock multiplier (256 for 16/32-bit, 384 for 24-bit)
    static constexpr i2s_mclk_multiple_t MCLK_MULTIPLE = I2S_MCLK_MULTIPLE_256;

    // TX/RX slot width overrides for Standard mode (I2S_SLOT_BIT_WIDTH_AUTO derives the width
    // automatically: matches BITS_PER_SAMPLE in STD mode, or widens TX to match RX TDM BCLK).
    static constexpr i2s_slot_bit_width_t TX_SLOT_BIT_WIDTH = I2S_SLOT_BIT_WIDTH_AUTO;
    static constexpr i2s_slot_bit_width_t RX_SLOT_BIT_WIDTH = I2S_SLOT_BIT_WIDTH_AUTO;
    static constexpr uint8_t RX_TDM_SLOTS = 0;       // 0 = Standard I2S RX
    static constexpr uint16_t RX_TDM_SLOT_MASK = 0;  // Ignored when RX_TDM_SLOTS == 0
  };
};  // SharedDefaults

#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S2
struct Defaults : public SharedDefaults {
  struct SpiBus : public SharedDefaults::SpiBus {
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_40;

    // Data Lanes
    static constexpr gpio_num_t PIN_QSPI_SDA_0 = GPIO_NUM_46;
    static constexpr gpio_num_t PIN_QSPI_SDA_1 = GPIO_NUM_45;
    static constexpr gpio_num_t PIN_QSPI_SDA_2 = GPIO_NUM_42;
    static constexpr gpio_num_t PIN_QSPI_SDA_3 = GPIO_NUM_41;
  };
  struct Display : public SharedDefaults::Display {
    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_21;
  };
  struct Usb : public SharedDefaults::Usb {
    static constexpr gpio_num_t PIN_USB_DM = GPIO_NUM_19;
    static constexpr gpio_num_t PIN_USB_DP = GPIO_NUM_20;
    static constexpr gpio_num_t PIN_UART_TX = GPIO_NUM_43;
    static constexpr gpio_num_t PIN_UART_RX = GPIO_NUM_44;
  };
  struct I2CConfig : public SharedDefaults::I2CConfig {
    static constexpr gpio_num_t PIN_SDA = GPIO_NUM_11;
    static constexpr gpio_num_t PIN_SCL = GPIO_NUM_10;
  };
  struct Touch : public SharedDefaults::Touch {
    static constexpr gpio_num_t PIN_INTERRUPT = GPIO_NUM_4;
  };
  struct lvgl : public SharedDefaults::lvgl {
    static constexpr uint8_t TASK_CORE_ID = 1;
  };
  struct Buzzer : public SharedDefaults::Buzzer {
    static constexpr gpio_num_t PIN_PWM = GPIO_NUM_13;
  };
  struct Audio : public SharedDefaults::Audio {
    static constexpr gpio_num_t PIN_AMP_ENABLE = GPIO_NUM_15;

    static constexpr gpio_num_t PIN_DATA_IN = GPIO_NUM_39;
    static constexpr gpio_num_t PIN_DATA_OUT = GPIO_NUM_47;
    static constexpr gpio_num_t PIN_BCK = GPIO_NUM_48;
    static constexpr gpio_num_t PIN_WS = GPIO_NUM_38;
    static constexpr gpio_num_t PIN_MCLK = GPIO_NUM_2;
  };
};  // Defaults
#endif

#if CONFIG_IDF_TARGET_ESP32
struct Defaults : public SharedDefaults {
  struct System : public SharedDefaults::System {
    static constexpr gpio_num_t PIN_BOOT = GPIO_NUM_0;
  };
  struct Usb : public SharedDefaults::Usb {
    static constexpr gpio_num_t PIN_UART_TX = GPIO_NUM_1;
    static constexpr gpio_num_t PIN_UART_RX = GPIO_NUM_3;
  };
  struct I2CConfig : public SharedDefaults::I2CConfig {
    static constexpr gpio_num_t PIN_SDA = GPIO_NUM_21;
    static constexpr gpio_num_t PIN_SCL = GPIO_NUM_22;
  };
  struct lvgl : public SharedDefaults::lvgl {
    static constexpr uint8_t TASK_CORE_ID = 1;
  };
};  // Defaults
#endif
#if CONFIG_IDF_TARGET_ESP32C6
struct Defaults : public SharedDefaults {
  struct System : public SharedDefaults::System {
    static constexpr gpio_num_t PIN_BOOT = GPIO_NUM_9;  // C6 uses 9, not 0.
  };
  struct SpiBus : public SharedDefaults::SpiBus {
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_7;
    static constexpr gpio_num_t PIN_MISO = GPIO_NUM_5;  // Shared with SdCard
    static constexpr gpio_num_t PIN_MOSI = GPIO_NUM_6;
  };
  struct Usb : public SharedDefaults::Usb {
    static constexpr gpio_num_t PIN_UART_TX = GPIO_NUM_16;
    static constexpr gpio_num_t PIN_UART_RX = GPIO_NUM_17;
  };
  struct I2CConfig : public SharedDefaults::I2CConfig {
    static constexpr gpio_num_t PIN_SDA = GPIO_NUM_18;
    static constexpr gpio_num_t PIN_SCL = GPIO_NUM_19;
  };
  struct Display : public SharedDefaults::Display {
    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_14;
    static constexpr gpio_num_t PIN_DATA_COMMAND = GPIO_NUM_15;
    static constexpr gpio_num_t PIN_RESET = GPIO_NUM_21;
    static constexpr gpio_num_t PIN_BACKLIGHT_PWM = GPIO_NUM_22;
  };
  struct IndicatorLed : public SharedDefaults::IndicatorLed {
    static constexpr gpio_num_t PIN_RGB = GPIO_NUM_8;
  };
  struct SdCard : public SharedDefaults::SdCard {
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_7;
    static constexpr gpio_num_t PIN_MISO = GPIO_NUM_5;
    static constexpr gpio_num_t PIN_MOSI = GPIO_NUM_6;
    static constexpr gpio_num_t PIN_CHIP_SELECT = GPIO_NUM_4;
  };
};  // Defaults
#endif

#if CONFIG_IDF_TARGET_ESP32C3
struct Defaults : public SharedDefaults {
  struct System : public SharedDefaults::System {
    static constexpr gpio_num_t PIN_BOOT = GPIO_NUM_9;  // C3 uses 9, not 0.
  };
  struct SpiBus : public SharedDefaults::SpiBus {
    static constexpr gpio_num_t PIN_SERIAL_CLOCK = GPIO_NUM_8;
    static constexpr gpio_num_t PIN_MISO = GPIO_NUM_9;
    static constexpr gpio_num_t PIN_MOSI = GPIO_NUM_10;
  };
  struct Usb : public SharedDefaults::Usb {
    static constexpr gpio_num_t PIN_UART_TX = GPIO_NUM_21;
    static constexpr gpio_num_t PIN_UART_RX = GPIO_NUM_20;
  };
  struct I2CConfig : public SharedDefaults::I2CConfig {
    static constexpr gpio_num_t PIN_SDA = GPIO_NUM_6;
    static constexpr gpio_num_t PIN_SCL = GPIO_NUM_7;
  };
};  // Defaults
#endif
}  // namespace halpp::detail
