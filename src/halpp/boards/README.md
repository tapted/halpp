# Board Presets (`halpp/boards`)

This directory contains reusable, **header-only** board configuration presets for off-the-shelf ESP32 devkits. Instead of copying pin tables and display initialization commands into every new project, a project's `hal/board.hpp` simply includes a preset from here and overrides only its application-specific settings.

---

## Supported Boards Index

| Board | SoC | Header & Struct | Key Hardware | Optional Components |
| :--- | :--- | :--- | :--- | :--- |
| **Waveshare ESP32-S3-Touch-LCD-1.85C V2** | ESP32-S3 | [`waveshare_185c_v2.hpp`](waveshare_185c_v2.hpp)<br/>`halpp::boards::Waveshare185CV2` | 360×360 round QSPI LCD (ST77916), CST816S capacitive touch, TCA9554 I2C EXIO, ES8311 speaker + ES7210 4-slot TDM mic w/ AEC, PCF85063A RTC, 1-wire SDIO SD card, 1S LiPo ADC divider | `esp_lcd_st77916` (+ `display/vendors/st77916.cpp`), `esp_lcd_touch_cst816s`, `esp_io_expander_tca9554` |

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
