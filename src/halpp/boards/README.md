# Board Presets (`halpp/boards`)

This directory contains reusable, **header-only** board configuration presets for off-the-shelf ESP32 devkits. Instead of copying pin tables and display initialization commands into every new project, a project's `hal/board.hpp` simply includes a preset from here and overrides only its application-specific settings.

---

## Supported Boards Index

| Board | SoC | Header & Struct | Key Hardware | Optional Components |
| :--- | :--- | :--- | :--- | :--- |
| **Waveshare ESP32-S3-Touch-LCD-1.85C V2** | ESP32-S3 | [`waveshare_185c_v2.hpp`](waveshare_185c_v2.hpp)<br/>`halpp::boards::Waveshare185CV2` | 360×360 round QSPI LCD (ST77916), CST816S capacitive touch, TCA9554 I2C EXIO, ES8311 speaker + ES7210 4-slot TDM mic w/ AEC, PCF85063A RTC, 1-wire SDIO SD card, 1S LiPo ADC divider | `esp_lcd_st77916` (+ `display/vendors/st77916.cpp`), `esp_lcd_touch_cst816s`, `esp_io_expander_tca9554` |
| **Waveshare ESP32-S3-Knob-Touch-LCD-1.8** | ESP32-S3 + ESP32-U4WDH | [`waveshare_knob_18.hpp`](waveshare_knob_18.hpp) (`WaveshareKnob18`)<br/>[`waveshare_knob_18_aux.hpp`](waveshare_knob_18_aux.hpp) (`WaveshareKnob18Aux`)<br/>[Hardware Notes](waveshare_knob_18.md) | 1.8″ 360×360 round QSPI LCD (ST77916), CST816S touch (direct GPIO RST/INT), dual SSCM110100 bidirectional rotary switches (`S3: 7/8`, `Aux: 19/22`), DRV2605L LRA haptics (`0x5A`), PCM5100A I2S DAC + CH445P mux (`S3 GPIO 0`) + `XSMT` (`Aux GPIO 32`), PDM mic, 4-bit SDMMC, 2:1 ADC divider, inter-MCU UART | `esp_lcd_st77916` (+ `display/vendors/st77916.cpp`), `esp_lcd_touch_cst816s` |
| **Waveshare ESP32-S3-ePaper-1.54G V2** | ESP32-S3 | [`waveshare_epaper_154g_v2.hpp`](waveshare_epaper_154g_v2.hpp)<br/>`halpp::boards::WaveshareEpaper154gV2`<br/>[Hardware Notes](waveshare_epaper_154g_v2.md) | 1.54″ 200×200 4-color BWRY e-Paper (`JD79660AA`, SPI), VBAT soft-power latch (`GPIO 17`) + switched EPD (`GPIO 6`) & Audio (`GPIO 42`) rails, `PCF85063ATL` RTC (`0x51`, `INT 5`), `SHTC3` Temp/RH (`0x70`), `ES8311` DAC+ADC + `NS4150B`, 1-bit SDMMC, 2:1 battery ADC (`GPIO 4`), active-LOW green LED (`GPIO 3`) | None (uses built-in `esp_lcd` SPI IO + `halpp::Jd79660`) |
| **Waveshare ESP32-S3-ePaper-1.54G V2** | ESP32-S3 (`PICO-1-N8R8`) | [`waveshare_epaper_154g_v2.hpp`](waveshare_epaper_154g_v2.hpp)<br/>`halpp::boards::WaveshareEpaper154gV2`<br/>[Hardware Notes](waveshare_epaper_154g_v2.md) | 1.54″ 200×200 4-color BWRY e-Paper (`JD79660AA`, SPI + `EPD3V3_EN`), `SHTC3` temp/RH (`0x70`), `PCF85063A` VBAT-backed RTC (`0x51`, `INT=5`), `ES8311` speaker+mic (`0x18`, `PA_EN=42`, `PA_CTRL=46`), `ETA6098` charger + `BAT_Control` latch (`GPIO 17`) + `BAT_KEY` (`GPIO 18`) + 2:1 ADC (`GPIO 4`), 1-bit SDMMC, green status LED (`GPIO 3`) | None (built-in `halpp::Jd79660` & `halpp::sensors::Shtc3`) |
| **Waveshare ESP32-C6-LCD-1.47** | ESP32-C6 | [`waveshare_c6_lcd_147.hpp`](waveshare_c6_lcd_147.hpp)<br/>`halpp::boards::WaveshareC6Lcd147` | 1.47″ 172×320 ST7789 SPI TFT LCD (`X_GAP=34`), SPI MicroSD slot (shared bus), WS2812 RGB LED (`GPIO 8`), breakout I2C (`GPIO 18/19`) | `esp_lcd` (built-in `st7789`), `led_strip` |
| **Seeed Studio XIAO ESP32-C3** | ESP32-C3 | [`seeed_xiao_esp32c3.hpp`](seeed_xiao_esp32c3.hpp)<br/>`halpp::boards::SeeedXiaoEsp32C3` | Minimal 11-pin edge breakout (`D0`–`D10` / `A0`–`A3` aliases), silkscreen I2C (`D4`/`D5`), SPI (`D8`–`D10`), UART0 (`D6`/`D7`), native USB (`GPIO 18/19`) | None |
| **ESP32-S3-DevKitC-1 (Generic)** | ESP32-S3 | [`esp32s3_devkitc.hpp`](esp32s3_devkitc.hpp)<br/>`halpp::boards::Esp32S3DevKitC`<br/>[Hardware Notes](esp32s3_devkitc.md) | Generic breadboard devkit: onboard WS2812 RGB LED (`GPIO 48` on v1.0), default FSPI IOMUX pins (`GPIO 9–14`), I2C (`GPIO 8/9`), native USB & UART0, strapping pins | `led_strip` (for onboard RGB LED) |

---

## Using a Board Preset

1. Create `hal/board.hpp` on your project's include path (`src/hal/board.hpp` or `main/hal/board.hpp`).
2. Either alias the preset directly or inherit from it to override specific sub-structs:

   ```cpp
   #pragma once

   #include "halpp/boards/waveshare_185c_v2.hpp"

   namespace halpp::board {
   // Direct use (no overrides):
   // using config = boards::Waveshare185CV2;

   // Sparse overrides:
   struct config : boards::Waveshare185CV2 {
     struct Display : Waveshare185CV2::Display {
       static constexpr uint8_t BACKLIGHT_DEFAULT = 60;
     };
   };
   }  // namespace halpp::board
   ```

3. **Optional components:** Each preset guards managed-component headers and driver function pointers (`NEW_PANEL_FUNC`, `VENDOR_CONFIG`, `NEW_TOUCH_FUNC`, `NEW_EXIO_FUNC`) with `#if __has_include(...)`. Projects that only use a subset of peripherals do **not** need to install unused managed components.
4. **Display vendor init tables:** Large panel initialization sequences live in [`../display/vendors/`](../display/vendors/) as `.cpp` files (also guarded with `#if __has_include(...)`). If your `CMakeLists.txt` uses `file(GLOB_RECURSE ... deps/halpp/src/halpp/display/*.cpp)`, they are picked up automatically; if you list source files manually, add the relevant vendor `.cpp` (e.g., `display/vendors/st77916.cpp`).

---

## Authoring a New Board Preset

When adding support for a new devkit, follow these conventions:

1. **Naming:** Use a short `<vendor>_<model>.hpp` filename and `halpp::boards::<VendorModel>` struct name (e.g., `waveshare_185c_v2.hpp` → `halpp::boards::Waveshare185CV2`).
2. **Self-contained pins:** Inherit from `halpp::detail::Defaults`, but declare **all** pins used by the board explicitly rather than relying on target defaults in `config_defaults.hpp`.
3. **Guard optional drivers:** Wrap managed-component `#include`s and driver bindings (`NEW_PANEL_FUNC`, `VENDOR_CONFIG`, `NEW_TOUCH_FUNC`, `NEW_EXIO_FUNC`, `esp_io_expander` masks) in `#if __has_include(<...>)` so headless or partial builds compile cleanly.
4. **Separate large vendor tables:** Put vendor LCD init command arrays in `src/halpp/display/vendors/<controller>.{hpp,cpp}` rather than inlining hundreds of lines into headers.
5. **Pin-map `static_assert`s:** Add a consolidated `static_assert` table at the bottom of the board header mapping every physical GPIO on the board to its config constant to catch typos and pin conflicts at compile time.
6. **Hardware-only defaults:** Include only hardware-intrinsic settings (pins, panel geometry/endianness, TDM slot layout, ADC voltage divider). Leave application choices (custom boot logos, app sample rates, Wi-Fi/MQTT settings) for the project's `hal/board.hpp`.
7. **Update this index:** Add a row for your new board to the [Supported Boards Index](#supported-boards-index) table above.
