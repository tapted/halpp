# Waveshare ESP32-S3-Knob-Touch-LCD-1.8 — Hardware Notes & `halpp` Guide

**Wiki:** https://www.waveshare.com/wiki/ESP32-S3-Knob-Touch-LCD-1.8  
**Board Headers:**
- Primary MCU (ESP32-S3R8): [`waveshare_knob_18.hpp`](waveshare_knob_18.hpp) (`halpp::boards::WaveshareKnob18`)
- Auxiliary MCU (ESP32-U4WDH): [`waveshare_knob_18_aux.hpp`](waveshare_knob_18_aux.hpp) (`halpp::boards::WaveshareKnob18Aux`)

---

## 1. Dual-MCU Architecture

This board houses **two independent ESP32 chips** on one PCB:
1. **Primary MCU (`U2`, `ESP32-S3R8`):** 16 MB external QSPI Flash (`W25Q128JVPIQ`) + 8 MB Octal PSRAM. Owns the 1.8″ round LCD, capacitive touch, haptic motor, PDM microphone, 4-bit SD card, battery ADC, rotary switch #1 (`SW2`), and the `CH445P` I2S mux selector (`GPIO 0`).
2. **Auxiliary MCU (`U14`, `ESP32-U4WDH`):** 4 MB embedded flash, Classic Bluetooth (A2DP/HFP). Owns rotary switch #2 (`SW1`), its own I2S TX feed into the `CH445P` mux, and — **critically** — the `PCM5100A` DAC's `XSMT` soft-mute pin (`GPIO 32`).

```mermaid
flowchart LR
    S3["ESP32-S3R8 (U2)<br/>16MB Flash / 8MB PSRAM"]
    AUX["ESP32-U4WDH (U14)<br/>Classic BT / 4MB Flash"]
    MUX["CH445P I2S Mux (U18)"]
    DAC["PCM5100A Stereo DAC (U12)<br/>3.5mm Line Out"]
    LCD["ST77916 360x360 QSPI LCD<br/>+ AO3400A Backlight"]
    I2C["Shared I2C (GPIO 11/12)<br/>CST816S (0x15) + DRV2605L (0x5A)"]
    MIC["MSM261D4030H1CPM<br/>PDM Mic (I2S0)"]
    SD["4-bit SDMMC TF Slot"]
    SW2["SW2 SSCM110100<br/>(EC1_A/B)"]
    SW1["SW1 SSCM110100<br/>(EC2_A/B)"]

    S3 -- "QSPI + RST(21) + BL(47)" --> LCD
    S3 -- "SDA(11)/SCL(12) + INT(9)/RST(10)" --> I2C
    S3 -- "PDM CLK(45)/DATA(46)" --> MIC
    S3 -- "4-bit SDMMC (2-6,42)" --> SD
    SW2 -- "GPIO 8 / 7" --> S3
    SW1 -- "GPIO 19 / 22" --> AUX

    S3 <-->|"UART TX(38)→RX(18) / RX(48)←TX(23)"| AUX
    S3 -- "I2S1 BCK(39)/WS(40)/DOUT(41)" --> MUX
    S3 -- "I2S_SWITCH_IN (GPIO 0: 1=S3, 0=AUX)" --> MUX
    AUX -- "I2S0 BCK(25)/DOUT(26)/WS(27)" --> MUX
    MUX --> DAC
    AUX -- "XSMT Soft-Mute (GPIO 32: 1=Unmute)" --> DAC
```

---

## 2. How to Use Both Presets in `hal/board.hpp`

Because ESP32-S3 (`CONFIG_IDF_TARGET_ESP32S3`) and ESP32 (`CONFIG_IDF_TARGET_ESP32`) are built as separate ESP-IDF targets (with distinct `gpio_num_t` enums — e.g. `GPIO_NUM_22..32` do not exist on S3, and `GPIO_NUM_40..48` do not exist on ESP32), **do not use a separate `config_aux.hpp`**. Every `halpp` driver reads `halpp::config`, so each target firmware simply maps `halpp::board::config` to its own preset.

If both firmwares share a repo (or `hal/board.hpp`), switch on `CONFIG_IDF_TARGET_*`:

```cpp
// main/hal/board.hpp
#pragma once

#if CONFIG_IDF_TARGET_ESP32S3
#include "halpp/boards/waveshare_knob_18.hpp"
namespace halpp::board {
using config = boards::WaveshareKnob18;
}
#elif CONFIG_IDF_TARGET_ESP32
#include "halpp/boards/waveshare_knob_18_aux.hpp"
namespace halpp::board {
using config = boards::WaveshareKnob18Aux;
}
#endif
```

---

## 3. Complete Pin Maps

### Primary MCU: `ESP32-S3R8` (`WaveshareKnob18`)

| GPIO | Net | Subsystem / Notes |
| :--- | :--- | :--- |
| `0` | `I2S_SWITCH_IN` | BOOT strapping (10 kΩ pull-up `R58`) + **`CH445P` mux select** (`1` = S3 owns DAC, `0` = Aux ESP32 owns DAC) |
| `1` | `BATT_ADC` | `ADC1_CH0`, 10 kΩ / 10 kΩ **2:1** voltage divider (`R62`/`R63`) |
| `2` | `SDMMC_D3` | 4-bit SDMMC Data 3 (10 kΩ pull-up `R49`) |
| `3` | `SDMMC_CMD` | 4-bit SDMMC Command (10 kΩ pull-up `R48`) |
| `4` | `SDMMC_SCK` | 4-bit SDMMC Clock |
| `5` | `SDMMC_D0` | 4-bit SDMMC Data 0 (10 kΩ pull-up `R47`) |
| `6` | `SDMMC_D1` | 4-bit SDMMC Data 1 (10 kΩ pull-up `R46`) |
| `7` | `EC1_B` | `SW2` `SSCM110100` CCW/left pulse contact (active-low, 10 kΩ pull-up `R59`) |
| `8` | `EC1_A` | `SW2` `SSCM110100` CW/right pulse contact (active-low, 10 kΩ pull-up `R60`) |
| `9` | `TP_INT` | CST816S touch interrupt |
| `10` | `TP_RST` | CST816S touch reset (**direct GPIO**, no EXIO) |
| `11` | `TP_SDA` / `HAPTIC_SDA` | Shared I2C SDA (5.1 kΩ pull-up `R5`) — CST816S (`0x15`) + DRV2605L (`0x5A`) |
| `12` | `TP_SCL` / `HAPTIC_SCL` | Shared I2C SCL (5.1 kΩ pull-up `R6`) |
| `13` | `LCD_QSPI_SCL` | ST77916 QSPI Clock |
| `14` | `LCD_QSPI_CS` | ST77916 QSPI Chip Select |
| `15`–`18` | `LCD_QSPI_D0..D3` | ST77916 QSPI Data 0–3 |
| `19` / `20` | `USB_DN` / `USB_DP` | Native USB D- / D+ |
| `21` | `LCD_RST` | ST77916 Reset (**direct GPIO**, no EXIO) |
| `22`–`37` | *(unavailable)* | `22`–`25` non-existent on S3; `26`–`32` internal QSPI Flash; `33`–`37` internal OPI PSRAM |
| `38` | `ESP32S3_TX` | Inter-MCU UART TX → Aux ESP32 `GPIO 18` |
| `39` | `S3_I2S_DAC_BCK` | `I2S_NUM_1` BCK → `CH445P` → `PCM5100A` |
| `40` | `S3_I2S_DAC_LRCK/WS` | `I2S_NUM_1` WS/LRCK → `CH445P` → `PCM5100A` |
| `41` | `S3_I2S_DAC_DIN` | `I2S_NUM_1` DOUT → `CH445P` → `PCM5100A` |
| `42` | `SDMMC_D2` | 4-bit SDMMC Data 2 (10 kΩ pull-up `R10`) |
| `43` / `44` | `U0TX` / `U0RX` | UART0 TX / RX |
| `45` | `PDM_MIC_SCK` | `MSM261D4030H1CPM` PDM Clock (`I2S_NUM_0`) |
| `46` | `PDM_MIC_DATA` | `MSM261D4030H1CPM` PDM Data (`I2S_NUM_0`, mono Left) |
| `47` | `LCD_BLK` | Backlight PWM (`Q1` `AO3400A` N-ch MOSFET, active-HIGH, 10 kΩ pulldown `R4`) |
| `48` | `ESP32S3_RX` | Inter-MCU UART RX ← Aux ESP32 `GPIO 23` |

*(Connector `U5` pin 23 `LCD_TE` is marked NC on the schematic and is not wired to any GPIO.)*

### Auxiliary MCU: `ESP32-U4WDH` (`WaveshareKnob18Aux`)

| GPIO | Net | Subsystem / Notes |
| :--- | :--- | :--- |
| `0` | `ESP32_IO0` | BOOT strapping (10 kΩ pull-up `R50`; `U10` USB-UART `DTR#` via 5.1 kΩ `R14`) |
| `1` / `3` | `ESP32_UART0_TX` / `RX` | UART0 to `U10` USB-UART bridge (`TX` via 470 Ω `R65`) |
| `18` | `ESP32S3_TX` | Inter-MCU UART **RX** ← S3 `GPIO 38` |
| `19` | `EC2_A` | `SW1` `SSCM110100` pulse contact A (active-low, 10 kΩ pull-up `R55`) |
| `22` | `EC2_B` | `SW1` `SSCM110100` pulse contact B (active-low, 10 kΩ pull-up `R56`) |
| `23` | `ESP32S3_RX` | Inter-MCU UART **TX** → S3 `GPIO 48` |
| `25` | `ESP32_I2S_DAC_BCK` | `I2S_NUM_0` BCK → `CH445P` (`S1A`) → `PCM5100A` |
| `26` | `ESP32_I2S_DAC_DIN` | `I2S_NUM_0` DOUT → `CH445P` (`S1B`) → `PCM5100A` |
| `27` | `ESP32_I2S_DAC_LRCK/WS` | `I2S_NUM_0` WS/LRCK → `CH445P` (`S1C`) → `PCM5100A` |
| `32` | `XSMT` | **`PCM5100A` Soft Mute** (`1` = unmute, `0` = soft mute) |
| `2, 4, 21, 33` | `ESP32_IO*` | Spare / labeled test pins |

---

## 4. Key Hardware Gotchas & Reuse Notes

### Display & Touch (Works with `halpp` Today)
- **Zero new vendor init code needed:** Waveshare's `08_LVGL_Test` demo used `esp_lcd_sh8601`, but its 185-command init array is **byte-for-byte identical** to `deps/halpp/src/halpp/display/vendors/st77916.cpp`. `WaveshareKnob18` directly reuses `esp_lcd_new_panel_st77916`, `st77916_waveshare_360x360_config`, `st77916_qspi_set_idle_mode`, and `st77916_qspi_set_sleep`.
- **No EXIO chip:** Both `LCD_RST` (`GPIO 21`) and `TP_RST` (`GPIO 10`) are direct GPIOs (`SKIP_RESET = false`, `Touch::PIN_RESET = GPIO_NUM_10`).

### Audio Gotchas (Dual-MCU DAC + PDM Mic)
- **`XSMT` soft-mute is on the auxiliary ESP32 (`GPIO 32`):** Even when the ESP32-S3 drives `GPIO 0` (`I2S_SWITCH_IN`) HIGH to claim the `CH445P` mux, the `PCM5100A` will stay muted unless the auxiliary ESP32-U4WDH drives `GPIO 32` (`XSMT`) HIGH!
- **`PCM5100A` needs no MCLK and no I2C:** `SCK` is tied to `GND` (enabling the internal PLL from `BCK`), and there is no I2C control interface — volume must be scaled in software (e.g., `halpp::audio::Mixer`/`Speaker`).
- **PDM RX requires `I2S_NUM_0` on ESP32-S3:** Because ESP32-S3 only supports PDM RX on `I2S_NUM_0` (and cannot mix PDM RX and STD TX on one port), `WaveshareKnob18::Audio` assigns `I2S_PORT = I2S_NUM_1` for `PCM5100A` STD TX and `PDM_RX_PORT = I2S_NUM_0` for the `MSM261D4030H1CPM` PDM mic.

### Rotary Switch (`SW2` / `SW1`: Alps Alpine `SSCM110100`)
- **Not a quadrature encoder!** Each `SSCM110100` has two independent normally-open active-low contacts (`A` pulses LOW on CW, `B` pulses LOW on CCW). Standard Gray-code quadrature decoders (`iot_knob` / PCNT quadrature) will misread it.
- Waveshare's demo (`bidi_switch_knob.c`) polls both pins every 3 ms via `esp_timer` forever (preventing light sleep) and has a bug in `iot_knob_delete()`.

### Haptics (`U13`: TI `DRV2605L`, I2C `0x5A`)
- `HAPTIC_EN` is hardwired to `3V3` — put the chip to sleep using the I2C `MODE` register's standby bit (`0x40`).
- `HAPTIC_TRIG` is hardwired to `GND` — use internal I2C trigger mode (`MODE_INTTRIG`, firing effects via the `GO` register `0x0C`).
- Drives an **LRA** (`LRA_P`/`LRA_N`), not an ERM! Waveshare's demo mistakenly used ERM Library 5 without enabling LRA mode; a proper driver should set `FEEDBACK_CONTROL` bit 7 (`N_ERM_LRA = 1`) and select **Library 6 (LRA)**.

---

## 5. Planned `halpp` Modules & Useful Datasheets

### Future `halpp` Modules for This Board
1. ~~**`halpp::gpio::BidiSwitchKnob`:**~~ *(Implemented in [`halpp/gpio/bidi_switch_knob.hpp`](../gpio/bidi_switch_knob.hpp))* — Interrupt-driven wrapper for bidirectional pulse switches (`SSCM110100`) built on `GpioIsr` any-edge interrupts + per-channel one-shot `esp_timer` confirmation armed directly from the ISR (`DEBOUNCE_US`), an opposite-contact snap-back lockout (`REVERSE_LOCKOUT_US`), zero idle polling, coalesced `MainLoop` callbacks, and `DefaultInstance` support.
2. ~~**`halpp::haptics::Drv2605`:**~~ *(Implemented in [`halpp/haptics/drv2605.hpp`](../haptics/drv2605.hpp))* — Zero-allocation I2C driver on `I2CDevice` + `DefaultInstance<Drv2605>` supporting LRA/ERM mode, Library 6 presets, multi-slot sequences, RTP, auto-calibration, and I2C standby.
3. ~~**PDM RX & Generic I2S Audio in `halpp::audio`:**~~ *(Implemented in [`halpp/audio/i2s_master.cpp`](../audio/i2s_master.cpp), [`generic_speaker.hpp`](../audio/generic_speaker.hpp), [`generic_microphone.hpp`](../audio/generic_microphone.hpp))* — Independent PDM RX on `I2S_NUM_0` for `MSM261D4030H1CPM` and generic I2S TX for `PCM5100A`.
4. **`halpp::SdCard`:** Shared 1-wire / 4-bit SDMMC + SDSPI driver (this board has clean 4-bit SDMMC with external 10 kΩ pull-ups).

### Datasheets Worth Downloading from the Wiki
- **TI DRV2605L** — Register map, LRA closed-loop/auto-cal sequence, and Library 6 waveform list.
- **Alps Alpine SSCM110100** — Contact bounce timing and mechanical specs.
- **MSM261D4030H1CPM** — PDM clock range and acoustic sensitivity.
- **TI PCM5100A** & **CH445P** — Optional quick references (`PCM5100A` internal PLL & `XSMT` timing; `CH445P` mux truth table).
