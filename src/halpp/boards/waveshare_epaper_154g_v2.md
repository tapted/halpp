# Waveshare ESP32-S3-ePaper-1.54G V2 — Hardware Notes & `halpp` Guide

**Wiki:** https://docs.waveshare.com/ESP32-S3-ePaper-1.54G  
**Board Header:** [`waveshare_epaper_154g_v2.hpp`](waveshare_epaper_154g_v2.hpp) (`halpp::boards::WaveshareEpaper154gV2`)

---

## 1. Hardware Revisions (V1 vs. V2)

| Feature | V1 | V2 ("V2" sticker / silkscreen) |
| :--- | :--- | :--- |
| **MCU Module** | `ESP32-S3FH4R2` | **`ESP32-S3-PICO-1-N8R8`** |
| **Flash** | 4 MB QSPI | **8 MB QSPI** (`CONFIG_ESPTOOLPY_FLASHSIZE_8MB=y`) |
| **PSRAM** | 2 MB Quad | **8 MB Octal** (`CONFIG_SPIRAM_MODE_OCT=y`) |
| **Deep Sleep** | Baseline | Optimized whole-board sleep leakage |
| **Firmware Compat** | Not interchangeable with V2 | Not interchangeable with V1 (different flash/PSRAM config) |

---

## 2. Power Architecture & Deep-Sleep Guide

This board is built for battery operation and has **three MOSFET-switched power domains** plus a standalone charger:

```mermaid
flowchart LR
    USB["USB-C VBUS (5V)"] --> D4["D4 MBR230LSFT1G"] --> VSYS["VSYS -> MP1605 Buck -> 3V3 (2A max)"]
    USB --> ETA["ETA6098 Charger<br/>(0.2A via R35=820k; NO I2C)<br/>STAT -> Red LED (L2)"]
    BAT["1S LiPo VBAT"] --> Q4["Q4 AO3401 Latch<br/>(T2 8050 <- GPIO 17 BAT_Control)"] --> VSYS
    KEY2["Key2 PWR (GPIO 18)"] --> Q4
    VSYS --> Q2["Q2 AO3401<br/>(GPIO 6 EPD3V3_EN, Active-LOW)"] --> EPD["JD79660AA e-Paper"]
    VSYS --> Q6["Q6 AO3401<br/>(GPIO 42 PA_EN, Active-LOW)"] --> AUD["PAVCC/A3V3: ES8311 + NS4150B + MIC2"]
    BAT -. "D1/D2 RB521S-30" .-> RTC["PCF85063ATL (VBAT-backed)"]
```

### Critical Low-Power Rules
1. **Latch `BAT_Control` (`GPIO 17`, active-HIGH) immediately at boot:**
   - When waking on battery via `Key2` (`PWR`), `Q4` only stays conducting while the user holds the button until firmware drives `GPIO 17` HIGH (`halpp::BoardPower::latch_vbat()`).
   - **Hard Power-Off (~0 µA):** Releasing GPIO hold and driving `GPIO 17` LOW disconnects `VBAT` from `VSYS`. The board stays completely off until `PWR` is pressed or USB is plugged in. (`PCF85063ATL` still retains time via `D1`/`D2`!)
   - **Deep Sleep with RTC Wake:** `PCF85063ATL`'s `RTC_INT` (`GPIO 5`) only connects to the ESP32-S3, **not** to `Q4`. Therefore, scheduled deep sleep **must** hold `GPIO 17` HIGH via `rtc_gpio_hold_en()` (`halpp::BoardPower::enter_deep_sleep()`).
2. **All wake/latch pins are in the ESP32-S3 RTC GPIO domain (`0–21`):**
   - `GPIO 0` (`BOOT0`, 10 kΩ `R1`) and `GPIO 18` (`BAT_KEY`, 10 kΩ `R58`) have external pull-ups, but **`GPIO 5` (`RTC_INT`) is open-drain with NO external pull-up on the PCB**. `BoardPower::enter_deep_sleep()` enables `rtc_gpio_pullup_en()` and keeps `ESP_PD_DOMAIN_RTC_PERIPH` powered so `GPIO 5` stays HIGH during `ESP_EXT1_WAKEUP_ANY_LOW` deep sleep.
3. **Prevent ESD back-powering of the e-Paper panel:**
   - `EPD3V3_EN` (`GPIO 6`, active-LOW) cuts 3.3 V to the panel. Before setting `GPIO 6` HIGH, `halpp::Jd79660` sends `POF (0x02)` + `DSLP (0x07 0xA5)` and parks `RST`/`DC`/`CS`/`SCK`/`MOSI` LOW/isolated so no current leaks through the display's ESD diodes.
4. **No I²C on `ETA6098`:**
   - `ETA6098` is a standalone switching charger (`R35 = 820 kΩ` → 0.2 A). Its `STAT` pin only drives the red die of LED `L2` and is not readable by the MCU.
   - Battery voltage is read via `GPIO 4` (`ADC1_CH3`) through `R38` (200 kΩ 1%) / `R21` (200 kΩ 1%) = **2:1 divider** (`halpp::Battery`).

---

## 3. Complete GPIO Pin Map

| GPIO | Net | Subsystem / Notes |
| :--- | :--- | :--- |
| `0` | `BOOT0` | `Key1` BOOT button (active-LOW, 10 kΩ pull-up `R1`, RTC wake) |
| `1` | `GP1` | Expansion header `J1` (free GPIO / `ADC1_CH0`) |
| `2` | `GP2` | Expansion header `J1` (free GPIO / `ADC1_CH1`) |
| `3` | `LED_G` | Green status LED (`L2`, active-LOW) + broken out on `J1` |
| `4` | `BAT_ADC` | Battery voltage ADC (`ADC1_CH3`, 200 kΩ / 200 kΩ **2:1** divider) |
| `5` | `RTC_INT` | `PCF85063ATL` open-drain alarm/timer interrupt (active-LOW, **no external pull-up**, requires internal RTC pull-up in deep sleep) |
| `6` | `EPD3V3_EN` | e-Paper 3.3 V MOSFET gate (`Q2` `AO3401`, **active-LOW**, 10 kΩ pull-up `R71`) |
| `7` | `EPD_TP_RST` | Optional touch FPC `L1` reset (unpopulated on non-touch 1.54G SKU) |
| `8` | `EPD_BUSY` | `JD79660AA` `BUSY_N` (**active-LOW**: `0` = busy, `1` = idle) |
| `9` | `EPD_RST` | `JD79660AA` `RST_N` (active-LOW) |
| `10` | `EPD_D/C` | `JD79660AA` Data/Command (`0` = cmd, `1` = data) |
| `11` | `EPD_CS` | `JD79660AA` SPI Chip Select (active-LOW) |
| `12` | `EPD_SCLK` | `JD79660AA` SPI Clock (`SPI2_HOST`) |
| `13` | `EPD_SDI` | `JD79660AA` SPI MOSI (`SPI2_HOST`, 4-wire mode, `BS` tied to GND via `R48`) |
| `14` | `I2S_MCLK` | `ES8311` Master Clock |
| `15` | `I2S_SCLK` | `ES8311` Bit Clock (BCK) |
| `16` | `I2S_ASDOUT` | `ES8311` ADC Data Out → ESP32-S3 I2S RX (analog MEMS mic `MIC2`) |
| `17` | `BAT_Control` | Soft-power `VBAT` latch (`T2`→`Q4`, **active-HIGH**; hold in deep sleep!) |
| `18` | `BAT_KEY` | `Key2` PWR button (active-LOW via `D9`, 10 kΩ pull-up `R33`, RTC wake) |
| `19` / `20` | `U_N` / `U_P` | Native USB D- / D+ (`22 Ω` series `R54`/`R56`; also on `J1`) |
| `21` | `EPD_TP_INT` | Optional touch FPC `L1` interrupt (unpopulated on non-touch 1.54G SKU) |
| `22`–`37` | *(unavailable)* | `22`–`25` N/A on S3; `26`–`32` internal 8 MB QSPI Flash; `33`–`37` internal 8 MB OPI PSRAM |
| `38` | `I2S_LRCK` | `ES8311` Word Select (WS/LRCK) |
| `39` | `SD_CLK` | MicroSD 1-bit SDMMC Clock |
| `40` | `SD_MISO` | MicroSD 1-bit SDMMC Data 0 (10 kΩ pull-up) |
| `41` | `SD_MOSI` | MicroSD 1-bit SDMMC Command (10 kΩ pull-up; `SD_CS` NC via `R41`) |
| `42` | `PA_EN` | Audio island 3.3 V MOSFET gate (`Q6` `AO3401`, **active-LOW**, 10 kΩ pull-up `R73`) |
| `43` / `44` | `U0TXD` / `U0RXD` | UART0 on `J1` expansion header (no onboard USB-UART bridge) |
| `45` | `I2S_DSDIN` | `ES8311` DAC Data In ← ESP32-S3 I2S TX |
| `46` | `PA_CTRL` | `NS4150B` mono speaker amp enable (**active-HIGH**, 10 kΩ pulldown `R69`) |
| `47` / `48` | `I2C_SDA` / `I2C_SCL` | Shared I²C bus (4.7 kΩ pull-ups `R20`/`R70`; also on `J1`) |

---

## 4. Peripheral & `halpp` Module Notes

### 1.54" 4-Color e-Paper (`JD79660AA`, `halpp::Jd79660`)
- **Resolution & Packing:** 200 × 200, 2 bits per pixel (`10,000` bytes total, 4 pixels/byte MSB-first):
  - `0x0` = Black, `0x1` = White, `0x2` = Yellow, `0x3` = Red.
- **Control Pins & Unwired `J10` Signals:**
  - All 6 active 4-wire SPI/control pins (`BUSY=8`, `RST=9`, `D/C=10`, `CS=11`, `SCLK=12`, `SDI=13`) plus the power MOSFET (`EPD3V3_EN=6`) are wired to ESP32-S3 GPIOs.
  - `BS` (pin 8) is tied to `GND` via `R48` (`0 Ω`) → locked to 4-wire SPI.
  - `TSCL` / `TSDA` (pins 6–7, optional external LM75 I²C master port) are left **NC**.
  - `SDI` is write-only in standard 4-wire SPI (no `MISO` line), so SPI readback commands (`R40H TSC`, `R51H LPD`, `R70H REV`, `R81H VV`, `R92H RMTP`) are unused.
- **Built-In Temperature Sensor:** The `JD79660AA` includes an internal temperature sensor used automatically to select the factory-calibrated MTP waveform LUT (`R00H PSR` param 2 = `0x29` sets `TS_AUTO = 1` on reset; `R41H TSE` defaults to `0x00`, internal sensor enabled with `0 °C` offset). No external sensor wiring is required.
- **Refresh Modes, PLL & Auto-Partial (`R83H PTL`):**
  - `EpdRefreshMode::Standard`: ~20.6 s at room temperature (`EpdPllRate::Dynamic`, best 4-color saturation).
  - `EpdRefreshMode::Fast`: ~17.6 s (`Dynamic`) or **~11.1 s** (`EpdPllRate::Hz120`, `R30H = 0x07`) via `0xE0=0x02`, `0xE6=0x5D` (tunable via `set_fast_temp_code()`), `0xA5=0x00`.
  - **Auto-diff Partial Window (`R83H PTL`, default `EpdPartialMode::Auto`):** `Jd79660` keeps a 10 KB `committed_fb_` copy of the last physically refreshed pixels and diffs the target framebuffer to program `R83H (PTL)` (`PMODE=1`, `PTH_ENB=0`) to the tightest 4-pixel-X-aligned bounding box of changed pixels (with `EpdBorder::Floating` so the bezel stays still). Untouched regions do not blank or ghost even across full `EPD3V3_EN` power-gating between commits. Total `DRF` duration remains fixed by the PLL frame count (~11.1 s at 120 Hz), and cold boots / deep-sleep wakes / `force=true` / mirror or border changes automatically fall back to a clean full-panel refresh.
- **Hardware Mirroring & Border Color:**
  - **Mirror (`R00H PSR` `SHL` bit 2 / `UD` bit 3):** Initialized from `config::Display::{MIRROR_X, MIRROR_Y}` and changeable at runtime via `Display::mirror(mirror_x, mirror_y)`.
  - **Border (`R50H CDI` `VBD[2:0]` with `DDX=1`, `CDI=0111`):** Configurable via `Jd79660::set_border(EpdBorder)` (`Black=0x17`, `White=0x37` default, `Yellow=0x57`, `Red=0x77`, `Floating=0x97`). Both mirror and border settings are folded into the commit hash so changes always trigger a physical refresh.
- **LVGL & Async Worker Integration:** LVGL renders into an 80 KB `RGB565` buffer in PSRAM (`USE_PSRAM_BUFFER = true`, `DOUBLE_BUFFERED = false`). `Jd79660::draw_bitmap()` quantizes/dithers (`Nearest` or `FloydSteinberg`) into a 10 KB 2-bpp staging buffer synchronously. A dedicated low-priority FreeRTOS worker (`epd_commit`, triple-buffered with 10 KB internal DMA `tx_fb_`) runs the full power-gated cycle (`EPD3V3_EN` ON held LOW → SPI init → `RST` held HIGH → init → DMA `0x10` → `DRF` with 500 ms tickless `wait_busy()` slices + `BUSY_N` edge IRQ → `POF` → `DSLP` → pin isolation → `EPD3V3_EN` OFF). `refresh_async()` / `commit_async()` coalesce rapid updates without blocking `main_loop`; the last committed hash persists in `RTC_DATA_ATTR` across deep sleep to skip unchanged frames.

### `SHTC3` Temperature & Humidity Sensor (`0x70`, `halpp::sensors::Shtc3`)
- Draws ~45 µA idle vs. **0.3 µA** in sleep (`0xB098`). `halpp::sensors::Shtc3` wakes (`0x3517`), measures (`0x7866` normal / `0x609C` low-power), validates both CRC-8 checksums (poly `0x31`, init `0xFF`), and unconditionally returns the chip to sleep on every read.
- **Thermal self-heating note:** Waveshare's continuous-awake demo subtracts `4.0 °C` to compensate for ESP32-S3/charger self-heating. Because deep-sleep duty cycles run near ambient temperature, `SHTC3_TEMP_OFFSET_C` defaults to `0.0f` and can be overridden in your project's `hal/board.hpp` if needed.

### `PCF85063ATL` RTC (`0x51`, `halpp::Pcf85063A`) & I²C Recovery
- Reuses existing `halpp::Pcf85063A`. `CLKOUT` is disabled (`COF = 0b111`) to save standby current. Use `set_alarm_in_seconds()` before `BoardPower::enter_deep_sleep()` for periodic wake cycles.
- Because `PCF85063ATL` remains VBAT-backed across MCU resets, `I2CMaster::recover_if_stuck()` automatically checks `SDA`/`SCL` at init and on `ESP_ERR_TIMEOUT` / `ESP_ERR_INVALID_RESPONSE` in `I2CDevice`, clocking 9 SCL pulses if a reset interrupted a read mid-byte.

### Audio & Deferred `halpp` Modules
- **Speaker (`ES8311` DAC + `NS4150B` mono amp):** Works out of the box with `halpp::Es8311` once `BoardPower::set_audio_power(true)` drives `PA_EN` (`GPIO 42`) LOW (with `PA_CTRL` `GPIO 46` managed by `Speaker::PIN_AMP_ENABLE`). Call `BoardPower::set_audio_power(false)` after playback to cut audio rail quiescent draw.
- **Microphone (`ES8311` ADC — deferred):** Unlike the 1.85C V2 (which uses `ES8311` + `ES7210`), this board connects analog MEMS mic `MIC2` directly to `ES8311` `MIC1P`/`MIC1N` and returns audio on `I2S_ASDOUT` (`GPIO 16`). `halpp::Es8311` currently subclasses `Speaker` only — a future uplift should expose its ADC path (implementing `Microphone` or a paired adapter).
- **MicroSD (`SdCard` 1-bit SDMMC — deferred):** `GPIO 39/40/41` are mapped in `SdCard` (`BUS_WIDTH = 1`, `PIN_CHIP_SELECT = GPIO_NUM_NC`) ready for a future `halpp::storage::SdCard` module.
