# `halpp` — Project Guide for AI Agents

`halpp` is a standalone, zero-exception, zero-runtime-heap C++20/C++26 Hardware Abstraction Layer for ESP-IDF (v5.x / v6.x), designed to be consumed as a git submodule across multiple ESP32 projects.

**Read first:**
- [`README.md`](README.md) — Integration guide, `hal/board.hpp` examples, and directory map.
- [`src/README.md`](src/README.md) — Core design philosophy (`EspResult`/`EspError`, RAII, `DefaultInstance<T>`, zero-allocation idioms).
- [`src/halpp/boards/README.md`](src/halpp/boards/README.md) — Supported devkit presets and board authoring checklist.

---

## 1. Repository Boundaries & Dependencies

- **Standalone Submodule:** Keep `src/halpp/` completely free of consumer-specific headers or Kconfig symbols (`CONFIG_ESPUCK_*`, etc.). All board-specific knowledge enters through `halpp::config` (`halpp/config.hpp`).
- **Required Sibling Dependency (`espbase`):** `halpp` builds on `espbase` primitives — reuse them rather than reimplementing:
  - `EspResult<T>` / `EspError` (`espbase/esp_result.hpp`)
  - `GpioPin` / `GpioIsr` (`espbase/gpio.hpp`)
  - `MainLoopBase` / `main_loop` (`espbase/main_loop.hpp`)
  - `EspTimer` (`espbase/esp_timer.hpp`), `EspTask` (`espbase/esp_task.hpp`)
  - `ShutdownRegistry` (`espbase/shutdown_registry.hpp`)
- **Consumer CMake Integration:** Consumers either `GLOB_RECURSE` `deps/halpp/src/halpp/<module>/*.cpp` or list `.cpp` files explicitly.
  - When adding a **new `.cpp` file**, note that `GLOB_RECURSE` without `CONFIGURE_DEPENDS` requires `idf.py reconfigure` to pick it up, and explicit-list consumers must add it manually.

---

## 2. Compile-Time Configuration (`halpp::config`) & Board Presets

`halpp/config.hpp` resolves `halpp::config` through a 4-layer compile-time inheritance chain:

```text
halpp::detail::SharedDefaults       (src/halpp/config_defaults.hpp — portable fallbacks)
  └─ halpp::detail::Defaults        (src/halpp/config_defaults.hpp — CONFIG_IDF_TARGET_* SoC defaults)
       └─ halpp::boards::<Board>    (src/halpp/boards/*.hpp — optional reusable devkit preset)
            └─ halpp::board::config (consumer's hal/board.hpp — project overrides)
```

### Rules for Config Keys & Defaults
1. **Always add a safe fallback to `SharedDefaults`** (`src/halpp/config_defaults.hpp`) when introducing a new config field (e.g., `GPIO_NUM_NC`, `false`, `nullptr`, `0`) so every existing board and consumer compiles untouched.
2. **Sync portable keys with `emulated/halpp/config.hpp`:** Any `halpp::config::*` field read by consumer code that also builds on desktop SDL (e.g., `Audio::MIC_IS_STEREO`, `Audio::RX_TDM_SLOTS`) must also exist in `emulated/halpp/config.hpp` using portable C++ types (no ESP-IDF enums like `i2s_slot_mode_t`).
3. **Target-specific GPIOs in `config_defaults.hpp`:** Keep `CONFIG_IDF_TARGET_ESP32`, `ESP32S3`/`ESP32S2`, `ESP32C6`, and `ESP32C3` separate — e.g., `GPIO_NUM_40..48` do not exist on original ESP32, and `GPIO_NUM_22..25` do not exist on ESP32-S3.

### Rules for Board Presets (`src/halpp/boards/*.hpp`)
- **Header-only & lightweight:** Inherit from `detail::Defaults` and override only the nested structs that differ.
- **Guard optional managed components:** Wrap `#include <esp_lcd_*>`, `<esp_io_expander*>`, etc., with `#if __has_include(...)` so projects only pull in drivers they actually use.
- **Avoid circular includes:** Never include `halpp` driver headers that themselves `#include "halpp/config.hpp"` (e.g., `es8311.hpp`, `bidi_switch_knob.hpp`) inside a board header (`config.hpp` → `hal/board.hpp` → `boards/*.hpp` would cycle).
- **Pin-map verification:** Include a consolidated `static_assert(GPIO_NUM_X == ...)` block at the bottom of every board header covering all wired pins.
- **Dual-MCU boards:** Create separate presets (e.g., `waveshare_knob_18.hpp` + `waveshare_knob_18_aux.hpp`) selected via `CONFIG_IDF_TARGET_*` in the consumer's `hal/board.hpp`. Do **not** create a parallel `config_aux.hpp`.
- **Update the index:** Add every new board preset to [`src/halpp/boards/README.md`](src/halpp/boards/README.md).

---

## 3. Driver & Module Conventions

### `DefaultInstance<T>` (`src/halpp/core/default_instance.hpp`)
- Inherit from `DefaultInstance<T>` for single-instance-per-board peripherals (`Battery`, `Exio`, `Pcf85063A`, `Touch`, `Display`, `BidiSwitchKnob`, etc.).
- **Preferred config pattern:** Store `const Config config_{};` with member defaults initialized directly from `halpp::config::*`:
  ```cpp
  struct Config {
    gpio_num_t pin_a = halpp::config::Knob::PIN_A;
    Callback on_rotate = nullptr;
    void* ctx = nullptr;
  };
  constexpr MyDriver() = default;
  explicit constexpr MyDriver(Config config) : config_(config) {}
  ```
  This allows `MyDriver::init_default()` **and** `MyDriver::init_default({.on_rotate = cb, .ctx = this})` with zero boilerplate, no `use_board_config_` flag, and no runtime mutexes for immutable callbacks.
- **Non-movable drivers:** Classes holding `GpioIsr` (which bind `this` as ISR arg) should delete copy and move operations; `DefaultInstance::init_default(...)` constructs them in-place inside `std::optional<T>` via `emplace_default_instance()`.
- **Shutdown cleanup:** Implement `EspResult<> reset()` and call it from `~T()`. `DefaultInstance` automatically registers `deinit_default()` with `ShutdownRegistry`.

### Base-Class Hoisting & `GPIO_NUM_NC` Safety
- When adding stateless/generic drivers (e.g., `GenericSpeaker`, `GenericMicrophone`), hoist shared lifecycle, DMA draining, refcounting, and default no-op codec hooks into the base class (`Speaker`, `Microphone`) rather than duplicating code.
- Always guard optional pins with `if (pin != GPIO_NUM_NC)` before calling `gpio_set_direction()` / `gpio_set_level()`.

### Subsystem Notes
- **Display & Touch (`src/halpp/display/`):**
  - Reusable vendor init command tables live in `src/halpp/display/vendors/` (e.g., `st77916.{hpp,cpp}`) and are wired through `Display::VENDOR_CONFIG` / `NEW_PANEL_FUNC`.
  - Display and Touch resets support both direct GPIO (`PIN_RESET`) and I2C EXIO (`PIN_MASK_RESET`).
  - `Touch` (`touch.cpp`) automatically propagates `config::Display::{SWAP_XY, MIRROR_X, MIRROR_Y}` into `esp_lcd_touch_config_t::flags`.
- **Audio (`src/halpp/audio/`):**
  - `I2SMaster` supports full-duplex STD/TDM on `I2S_PORT` **and** independent PDM RX on `PDM_RX_PORT` (`I2S_NUM_0` on ESP32-S3) alongside STD TX on `I2S_PORT` (`I2S_NUM_1`).
  - **ESP32-S3 full-duplex constraint:** Always initialize TX first (clock master) and RX second (slave) to satisfy internal MCLK/BCLK ratios.
  - `Speaker` handles optional `PIN_AMP_ENABLE` and `PIN_I2S_MUX` (e.g., `CH445P` mux on dual-MCU boards).
- **GPIO & Interrupts (`src/halpp/gpio/`):**
  - Design for **tickless light sleep**: use `GpioIsr` + `esp_timer_get_time()` timestamps instead of periodic polling timers.
  - Never invoke user callbacks from ISR context — coalesce state in atomics and dispatch to task context via `MainLoopBase::push_func_from_isr()`.

---

## 4. ESP-IDF / Xtensa / C++26 Gotchas

1. **Xtensa IRAM ISR placement:** ISR handlers must be plain non-template `IRAM_ATTR` functions defined in `.cpp` (template trampolines can emit COMDAT `.literal.*` sections into flash and crash during flash cache disable).
   - **IRAM-safe:** `esp_timer_get_time()`, `gpio_get_level()`, `std::atomic` ops, `MainLoopBase::push_func_from_isr()`, FreeRTOS `*FromISR` APIs.
   - **Not IRAM-safe:** `esp_timer_start_once()`, `ESP_LOG*`, heap allocation, `std::mutex`.
2. **`if constexpr` + `static_assert` in non-template functions:** GCC evaluates `static_assert` even in discarded `if constexpr` branches of non-template functions. Template the helper (e.g., `template <typename Cfg = AudioCfg>`) so the condition is value-dependent (see `resolve_tx_slot_bit_width` in `src/halpp/audio/i2s_master.cpp`).
3. **`-Werror=address` on `constexpr` function pointers:** Comparing a `constexpr` function pointer directly to `nullptr` triggers `-Werror=address`. Check `std::is_same_v<std::decay_t<decltype(FN)>, std::nullptr_t>` instead (see `src/halpp/display/touch.cpp`).
4. **No `#if LV_USE_SDL` in `src/halpp/`:** Desktop host shims belong in `emulated/halpp/` (mirroring `src/halpp/` include paths). Share portable base types via `*Base` headers (e.g., `display_base.hpp`).

---

## 5. Verification Checklist

When changing `halpp` (typically from inside a consumer workspace like `espuck`):
1. Build **at least two distinct board presets** if available (e.g., a codec+EXIO board like `default` / Waveshare 1.85C V2 **and** a generic-audio/direct-GPIO/knob board like `knob` / Waveshare Knob 1.8) to catch `GPIO_NUM_NC`, `RX_TDM_SLOTS == 0`, and missing-default regressions.
2. Build the **desktop emulator / host tests** (`emulated/`) whenever modifying `config_defaults.hpp` or any header shared with host builds.
3. Keep existing code comments intact when refactoring or moving code (fix inaccurate comments, but don't strip useful hardware context).
