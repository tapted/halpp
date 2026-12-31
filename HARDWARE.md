# Supported Hardware (`halpp`)

This document lists the hardware chips, peripheral modules, and subsystems implemented in `halpp`. All drivers follow `halpp`'s core guarantees: exception-free `EspResult<T>` error handling, zero heap allocations in runtime hot paths, RAII resource ownership, and `DefaultInstance<T>` singletons where appropriate.

For complete off-the-shelf devkit pinouts combining these peripherals, see **[Built-in Board Presets](src/halpp/boards/README.md)**.

---

## Displays & Touch

> **Baseline ESP-IDF & Espressif Component Support:** Beyond the tested chips listed below, `halpp::GenericDisplay`, `halpp::display::Touch`, and `halpp::Exio` bind to factory function pointers (`NEW_PANEL_FUNC`, `NEW_TOUCH_FUNC`, `NEW_EXIO_FUNC`) in your board config—giving baseline support for other controllers bundled with ESP-IDF [`esp_lcd`](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/peripherals/lcd/index.html) or standard Espressif Registry components ([`esp_lcd_touch`](https://components.espressif.com/components/espressif/esp_lcd_touch), [`esp_io_expander`](https://components.espressif.com/components/espressif/esp_io_expander)).

| Chip / Module | Interface | Driver & Header | Highlights |
| :--- | :--- | :--- | :--- |
| [**Sitronix ST77916**](https://components.espressif.com/components/espressif/esp_lcd_st77916) | QSPI | `halpp::GenericDisplay`<br/>[`st77916.hpp`](src/halpp/display/vendors/st77916.hpp) | 360×360 round TFT init table, MIPI DCS Idle Mode (8-color low-power), sleep/wake settle sequencing, LVGL v9 |
| [**Sitronix ST7789**](https://www.buydisplay.com/download/ic/ST7789.pdf) | SPI | `halpp::GenericDisplay`<br/>[`generic_display.hpp`](src/halpp/display/generic_display.hpp) | `esp_lcd_panel_st7789` wrapper supporting custom geometry, `X_GAP` offsets (e.g. 172×320), color inversion, LEDC backlight fade |
| **Other `esp_lcd_*` Panels** | SPI / QSPI / I²C | `halpp::GenericDisplay`<br/>[`generic_display.hpp`](src/halpp/display/generic_display.hpp) | Baseline support for any ESP-IDF / Espressif Registry [`esp_lcd`](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/peripherals/lcd/index.html) panel driver configured via `Display::NEW_PANEL_FUNC` |
| [**Jadard JD79660 / JD79660AA**](https://www.good-display.com/product/465.html) | 4-wire SPI | `halpp::Jd79660`<br/>[`jd79660.hpp`](src/halpp/display/jd79660.hpp) | 4-color BWRY 2-bpp e-Paper driver with async FreeRTOS commit worker, auto-diff `R83H (PTL)` partial updates with Hi-Z border, `120 Hz` PLL fast refresh (~11.1 s), tunable `0xE6` fast-temp LUT, Nearest & Floyd-Steinberg dithering, RTC hash dedup, PSR mirror, CDI border, and power-gated refresh |
| [**Solomon Systech SSD1306**](https://cdn-shop.adafruit.com/datasheets/SSD1306.pdf) | I²C | `halpp::Ssd1306`<br/>[`ssd1306.hpp`](src/halpp/display/ssd1306.hpp) | Monochrome OLED with vertical-page transpose, page-aligned LVGL rounding, contrast fading, and hardware horizontal scroll |
| [**Hynitron CST816S**](https://files.waveshare.com/wiki/common/CST816S_Datasheet_EN.pdf) *(+ other [`esp_lcd_touch`](https://components.espressif.com/components/espressif/esp_lcd_touch))* | I²C (`0x15`) + IRQ | `halpp::display::Touch`<br/>[`touch.hpp`](src/halpp/display/touch.hpp) | Generic `esp_lcd_touch_new_i2c_*` wrapper (baseline support for standard Espressif touch components) with ISR-driven wake, phantom-click suppression, and LVGL indev |
| [**Holtek HT16K33**](https://cdn-shop.adafruit.com/datasheets/ht16K33v110.pdf) | I²C (`0x70`) | `halpp::I2C7Seg`<br/>[`i2c_7seg.hpp`](src/halpp/segmented/i2c_7seg.hpp) | 4-digit 7-segment LED backpack driver (ASCII/int/float/clock formatting, brightness, blink rate) plus `ClockTask` ([`clock_task.hpp`](src/halpp/segmented/clock_task.hpp)) |

---

## Audio & Acoustics

| Chip / Module | Interface | Driver & Header | Highlights |
| :--- | :--- | :--- | :--- |
| [**Everest ES8311**](https://components.espressif.com/components/espressif/esp_codec_dev) | I²C (`0x18`) + I²S | `halpp::Es8311`<br/>[`es8311.hpp`](src/halpp/audio/es8311.hpp) | Low-power mono codec (DAC + ADC): hardware volume, ramp fade, ALC, analog/digital mic routing, clean deep-sleep powerdown |
| [**Everest ES7210**](https://components.espressif.com/components/espressif/esp_codec_dev) | I²C (`0x40`–`0x43`) + I²S / TDM | `halpp::Es7210`<br/>[`es7210.hpp`](src/halpp/audio/es7210.hpp) | 4-channel audio ADC supporting 4-slot TDM capture, per-channel mic gain/volume, and AEC reference channel wiring |
| [**TI PCM5100A**](https://www.ti.com/product/PCM5100A) · [**MAX98357A**](https://cdn-shop.adafruit.com/product-files/3006/MAX98357A-MAX98357B.pdf) *(+ PCM5102, UDA1334A)* | I²S TX (Philips) | `halpp::GenericSpeaker`<br/>[`generic_speaker.hpp`](src/halpp/audio/generic_speaker.hpp) | Control-less I²S DACs and Class-D amps with optional amp-enable GPIO, external I²S mux selection, and software [`Mixer`](src/halpp/audio/mixer.hpp) |
| [**TDK INMP441**](https://invensense.tdk.com/wp-content/uploads/2015/02/INMP441.pdf) · **MSM261D4030H1CPM** | I²S RX / PDM RX | `halpp::GenericMicrophone`<br/>[`generic_microphone.hpp`](src/halpp/audio/generic_microphone.hpp) | Standard Philips I²S mics (including 24-in-32 slots) and hardware PDM-to-PCM decimation; pairs with [`AecProcessor`](src/halpp/audio/aec_processor.hpp) & [`VoiceAgc`](src/halpp/audio/voice_agc.hpp) |

---

## Sensors, RTC, RFID & I/O Expanders

| Chip / Module | Interface | Driver & Header | Highlights |
| :--- | :--- | :--- | :--- |
| [**Sensirion SHTC3**](https://sensirion.com/products/catalog/SHTC3) | I²C (`0x70`) | `halpp::sensors::Shtc3`<br/>[`shtc3.hpp`](src/halpp/sensors/shtc3.hpp) | Ultra-low-power temperature & humidity sensor: auto wake/sleep (`0.3 µA` sleep), Normal & Low-Power modes, dual CRC-8 validation |
| [**DHT11 / DHT22 (AM2302)**](https://cdn-shop.adafruit.com/datasheets/Digital+humidity+and+temperature+sensor+AM2302.pdf) *(via [`happy`](https://github.com/tapted/happy))* | 1-wire GPIO | `HAPPY::Sensors::DhtSensorReader`<br/>[`dht_sensor.hpp`](https://github.com/tapted/happy/blob/main/src/happy/sensors/dht_sensor.hpp) | Lives in `happy` (wrapping `esp-idf-lib/dht`) rather than `halpp`; adds `DHT11` / `DHT22` / `AM2301` / `SI7021` support with minimum read intervals and exponential failure backoff for robustness |
| [**NXP PCF85063A / ATL**](https://www.nxp.com/docs/en/data-sheet/PCF85063A.pdf) | I²C (`0x51`) + INT | `halpp::Pcf85063A`<br/>[`pcf85063.hpp`](src/halpp/rtc/pcf85063.hpp) | Real-time clock/calendar with Unix time helpers, absolute or relative (`set_alarm_in_seconds`) deep-sleep wake alarms, and automatic `I2CMaster` stuck-bus recovery across VBAT-backed resets |
| [**NXP PN532**](https://www.nxp.com/docs/en/nxp/data-sheets/PN532_C1.pdf) ([User Manual](https://www.nxp.com/docs/en/user-guide/141520.pdf)) | I²C (`0x24`) + IRQ / RST | `halpp::Pn532`<br/>[`pn532.hpp`](src/halpp/rfid/pn532.hpp) | 13.56 MHz NFC/RFID transceiver with IRQ-driven and polled passive target scanning, frame validation, and power-down/wake |
| [**TI TCA9554**](https://www.ti.com/product/TCA9554) *(+ other [`esp_io_expander`](https://components.espressif.com/components/espressif/esp_io_expander))* | I²C (`0x20`) | `halpp::Exio`<br/>[`exio.hpp`](src/halpp/exio/exio.hpp) | 8-bit I²C GPIO expander wrapper (baseline support for standard Espressif expander components) for panel/touch resets, SD CS/D3, and breakout pins |

---

## Haptics, Input, LEDs, Buzzer & Power

| Chip / Module | Interface | Driver & Header | Highlights |
| :--- | :--- | :--- | :--- |
| [**TI DRV2605 / DRV2605L**](https://www.ti.com/product/DRV2605L) | I²C (`0x5A`) | `halpp::haptics::Drv2605`<br/>[`drv2605.hpp`](src/halpp/haptics/drv2605.hpp) | LRA & ERM haptic motor driver: 123 Immersion ROM waveforms, 8-slot sequences, RTP, auto-calibration, I²C standby, and [`KnobBinding`](src/halpp/haptics/knob_binding.hpp) |
| [**Alps Alpine SSCM110100**](https://tech.alpsalpine.com/e/products/detail/SSCM110100/) | 2× GPIO + ISR | `halpp::gpio::BidiSwitchKnob`<br/>[`bidi_switch_knob.hpp`](src/halpp/gpio/bidi_switch_knob.hpp) | Interrupt-driven bidirectional rotary pulse switch with one-shot `esp_timer` debouncing, reverse-snapback guard, and zero idle polling |
| [**Worldsemi WS2812B**](https://cdn-shop.adafruit.com/datasheets/WS2812B.pdf) · [**SK6812**](https://cdn-shop.adafruit.com/product-files/1138/SK6812+LED+datasheet+.pdf) | RMT (1-wire) | `halpp::LedStrip`<br/>[`led_strip.hpp`](src/halpp/led_strip/led_strip.hpp) | RAII RMT addressable RGB & RGBW LED strips with HSV helpers and animated [`LedEffects`](src/halpp/led_strip/led_effects.hpp) |
| **Passive Piezo Buzzer** | LEDC PWM | `halpp::Passive`<br/>[`passive.hpp`](src/halpp/buzzer/passive.hpp) · [Guide](src/halpp/buzzer/README.md) | Tickless FreeRTOS state machine with flash-resident [`beeps`](src/halpp/buzzer/beeps.hpp) & [`melodies`](src/halpp/buzzer/melodies.hpp) |
| **LiPo Battery ADC & Switched Rails** | ADC1 + RTC GPIO | `halpp::Battery` · `halpp::BoardPower`<br/>[`battery.hpp`](src/halpp/battery/battery.hpp) · [`board_power.hpp`](src/halpp/system/board_power.hpp) | Calibrated oneshot voltage-divider battery telemetry, VBAT soft-power latching, MOSFET rail gating, and deep-sleep RTC GPIO hold/wake |
