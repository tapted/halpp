# ESP32-S3-DevKitC-1 (N16R8 / N8R2) — Hardware Notes & `halpp` Guide

**Docs:** https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s3/esp32-s3-devkitc-1/  
**Board Header:** [`esp32s3_devkitc.hpp`](esp32s3_devkitc.hpp) (`halpp::boards::Esp32S3DevKitC`)

---

## 1. Hardware Architecture & Core Specifications

The ESP32-S3-DevKitC-1 (commonly sold in **N16R8** and **N8R2** module variants) is a general-purpose breadboard development board exposing 44 pins in a dual-inline package (DIP) layout, dual USB Type-C ports, and an onboard addressable WS2812 RGB LED.

* **Processor:** Xtensa® dual-core 32-bit LX7 (Revision v0.2), up to 240 MHz.
* **External Flash:** 16 MB Boya Flash, 80 MHz, DIO Mode (N16R8; 8 MB on N8R2).
* **External PSRAM:** 8 MB Octal PSRAM (AP Vendor), 80 MHz (N16R8; 2 MB Quad PSRAM on N8R2).
* **Connectivity:** 2.4 GHz Wi-Fi (802.11 b/g/n) and Bluetooth 5 (LE) with Mesh support.
* **Power:** `AMS1117-3.3` LDO regulator for stable 3.3 V power, supported by 10 µF / 0.1 µF filtering capacitors for noise reduction.
* **Protection:** Integrated protection diodes to prevent current backflow to USB ports when using external power.
* **Console:** Hardware UART0 on `GPIO 43` (TX) / `GPIO 44` (RX) via onboard `CH343P` bridge, plus Native USB Serial/JTAG on `GPIO 19` / `GPIO 20`.

```mermaid
flowchart LR
    USB_OTG["USB-C (Native USB / OTG)"]
    USB_UART["USB-C (UART)"]
    BRIDGE["CH343P USB-UART<br/>+ Auto-Program (DTR/RTS)<br/>+ TX/RX LEDs"]
    LDO["AMS1117-3.3 LDO<br/>+ Backflow Diodes<br/>+ IN-OUT 5V Jumper"]
    S3["ESP32-S3 (N16R8 / N8R2)<br/>16MB Flash / 8MB Octal PSRAM"]
    RGB["Onboard WS2812 RGB LED<br/>(via 0R R3)"]
    BTNS["RST + BOOT (GPIO 0)"]
    DIP["44-Pin DIP Headers<br/>I2C (8/9), FSPI (9-14),<br/>14x Touch (1-14)"]

    USB_OTG -- "D-(19) / D+(20)" --> S3
    USB_UART --> BRIDGE
    BRIDGE -- "U0TX(43) / U0RX(44)" --> S3
    USB_OTG -. "5V" .-> LDO
    USB_UART -. "5V" .-> LDO
    LDO -- "3.3V (+ PWR LED)" --> S3
    S3 -- "GPIO 48 (v1.0) / 38 (v1.1)" --> RGB
    BTNS --> S3
    S3 <--> DIP
```

---

## 2. How to Use This Preset in `hal/board.hpp`

`halpp::boards::Esp32S3DevKitC` maps the native USB/UART pins, strapping pins (`BOOT`, `VSPI`, `LOG`), default FSPI (SPI2) IOMUX pins, common I2C breakout defaults (`GPIO 8`/`9`), and the onboard WS2812 RGB LED (`GPIO 48` on v1.0).

### Direct Use (v1.0 Breadboard Defaults)

```cpp
// src/hal/board.hpp
#pragma once

#include "halpp/boards/esp32s3_devkitc.hpp"

namespace halpp::board {
using config = boards::Esp32S3DevKitC;
}  // namespace halpp::board
```

### Extending for DevKitC-1 v1.1 or Custom Breadboard Peripherals

Inherit from `boards::Esp32S3DevKitC` and override only the nested structs you customize (for example, changing `IndicatorLed::PIN_RGB` to `GPIO_NUM_38` on v1.1 boards or adding sensors/displays):

```cpp
// src/hal/board.hpp
#pragma once

#include "halpp/boards/esp32s3_devkitc.hpp"

namespace halpp::board {
struct config : boards::Esp32S3DevKitC {
  // Override for DevKitC-1 v1.1 boards where the WS2812 moved from GPIO 48 to GPIO 38
  struct IndicatorLed : Esp32S3DevKitC::IndicatorLed {
    static constexpr gpio_num_t PIN_RGB = GPIO_NUM_38;
  };
};
}  // namespace halpp::board
```

---

## 3. Complete Pin Maps

### GPIO Function & `halpp` Preset Mapping (`Esp32S3DevKitC`)

| GPIO | `Esp32S3DevKitC` Constant | Function | Touch | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `0` | `System::PIN_BOOT` | BOOT | — | Strapping pin for download/bootloader mode |
| `1`–`2` | — | General IO / ADC1 | `T1`, `T2` | — |
| `3` | — | JTAG / ADC1 | `T3` | Hardware debugging / strapping |
| `4`–`7` | — | ADC1 / PWM | `T4`–`T7` | General IO |
| `8` | `I2CConfig::PIN_SDA` | **I2C SDA (Default)** | `T8` | Common breakout default (ESP32-S3 can map I2C to any GPIO) |
| `9` | `I2CConfig::PIN_SCL`<br/>`SpiBus::PIN_QSPI_SDA_3` | **I2C SCL (Default)** / `FSPIHD` | `T9` | **Overlap:** `GPIO 9` is shared with `FSPIHD` if QSPI is enabled |
| `10` | `SpiBus::PIN_CHIP_SELECT` | `FSPICS0` / ADC | `T10` | Default FSPI (SPI2) IOMUX CS |
| `11` | `SpiBus::PIN_MOSI`<br/>`SpiBus::PIN_QSPI_SDA_0` | `FSPID` / ADC | `T11` | Default FSPI (SPI2) IOMUX MOSI / QSPI D0 |
| `12` | `SpiBus::PIN_SERIAL_CLOCK` | `FSPICLK` / ADC | `T12` | Default FSPI (SPI2) IOMUX SCK |
| `13` | `SpiBus::PIN_MISO`<br/>`SpiBus::PIN_QSPI_SDA_1` | `FSPIQ` / ADC | `T13` | Default FSPI (SPI2) IOMUX MISO / QSPI D1 |
| `14` | `SpiBus::PIN_QSPI_SDA_2` | `FSPIWP` / ADC | `T14` | Default FSPI (SPI2) IOMUX QSPI D2 |
| `15`–`16` | — | `XTAL_32K` / ADC2 | — | Supports external 32 kHz crystal |
| `17`–`18` | — | UART1 / ADC2 | — | `U1TXD` (`17`) / `U1RXD` (`18`) |
| `19`–`20` | `Usb::PIN_USB_DM`<br/>`Usb::PIN_USB_DP` | **Native USB** | — | USB `D-` (`19`) / USB `D+` (`20`), Serial/JTAG & OTG |
| `21` | — | General IO | — | RTC power domain |
| `26`–`37` | *(internal / variant-dependent)* | Flash / Octal PSRAM | — | `26`–`32` internal Flash; `33`–`37` unavailable on N16R8 (Octal PSRAM) |
| `35`–`42` | — | JTAG / SPI / General IO | — | `MTMS`, `MTDI`, `MTCK`, SPI, PWM (`35`–`37` reserved on Octal PSRAM modules) |
| `43`–`44` | `Usb::PIN_UART_TX`<br/>`Usb::PIN_UART_RX` | **Serial Debug (UART0)** | — | `U0TXD` (`43`) / `U0RXD` (`44`) via onboard `CH343P` |
| `45` | `System::PIN_VSPI` | `VDD_SPI` Strapping | — | Selects `VDD_SPI` flash voltage at boot |
| `46` | `System::PIN_LOG` | ROM Log Strapping | — | Controls ROM boot log output |
| `47` | — | General IO | — | Often mislabeled as RGB LED on third-party pinout diagrams |
| `48` | `IndicatorLed::PIN_RGB` | **RGB LED (WS2812)** | — | Drives onboard WS2812 on v1.0 (moved to `GPIO 38` on v1.1) |

### 44-Pin DIP Header Layout

| Pin Position | PCB Label | GPIO / Primary Function | Features |
| :--- | :--- | :--- | :--- |
| **Left 1–2** | `3V3` | Power | 3.3 V Power Rail |
| **Left 3** | `RST` | Reset | System Reset |
| **Left 4–7** | `4`–`7` | `GPIO 4`–`7` | ADC1, `TOUCH4`–`7`, PWM |
| **Left 8–9** | `15`, `16` | `GPIO 15`, `16` | `XTAL_32K`, ADC2, PWM |
| **Left 10–11** | `17`, `18` | `GPIO 17`, `18` | `U1TXD` / `U1RXD`, ADC2, PWM |
| **Left 12** | `8` | `GPIO 8` | `SDA` (Default), ADC1, `TOUCH8`, PWM |
| **Left 13** | `3` | `GPIO 3` | JTAG, ADC1, `TOUCH3`, PWM |
| **Left 14** | `46` | `GPIO 46` | `LOG` strapping pin, PWM |
| **Left 15** | `9` | `GPIO 9` | `SCL` (Default) / `FSPIHD`, ADC1, `TOUCH9` |
| **Left 16–20** | `10`–`14` | `GPIO 10`–`14` | FSPI (`CS`/`MOSI`/`SCK`/`MISO`/`WP`), ADC, `TOUCH10`–`14`, PWM |
| **Left 21** | `5Vin` | Power | 5 V Input (Default) / Output (with `IN-OUT` jumper mod) |
| **Left 22** | `GND` | Ground | Common Ground |
| | | | |
| **Right 1** | `GND` | Ground | Common Ground |
| **Right 2–3** | `TX`, `RX` | `GPIO 43`, `44` | `U0TXD` / `U0RXD` (Serial Debug via `CH343P`) |
| **Right 4–5** | `1`, `2` | `GPIO 1`, `2` | ADC1, `TOUCH1`–`2`, PWM |
| **Right 6–13** | `42`–`35` | `GPIO 42`–`35` | `MTMS`, `MTDI`, `MTCK`, SPI, PWM (`35`–`37` used by Octal PSRAM on N16R8) |
| **Right 14** | `0` | `GPIO 0` | **BOOT** (Strapping Pin) |
| **Right 15–16** | `45`, `48` | `GPIO 45`, `48` | `VDD_SPI` strapping (`45`), PWM; onboard WS2812 RGB LED (`48` on v1.0) |
| **Right 17** | `47` | `GPIO 47` | General GPIO (often mislabeled as RGB LED) |
| **Right 18** | `21` | `GPIO 21` | RTC Power Domain |
| **Right 19–20** | `20`, `19` | `GPIO 20`, `19` | **USB D+ / D-** (Native USB) |
| **Right 21–22** | `GND` | Ground | Common Ground |

---

## 4. Key Hardware Gotchas, Modifications & Peripheral Notes

### Ports & Communication Modes
The board features two Type-C USB ports with distinct hardware pathways:
* **USB Mode (Native USB & OTG):** Directly connected to the ESP32-S3 **USB Serial/JTAG Controller** (`GPIO 19` / `20`). Best for hardware-level debugging (JTAG) and high-speed data transfer.
* **UART Mode (Hardware Serial):** Uses an onboard **CH343P USB-to-Serial chip** connected to `GPIO 43` (TX) and `GPIO 44` (RX). Best for standard programming, serial monitoring, and general debugging in ESP-IDF, Arduino, or MicroPython.
* **Auto-Program Circuit:** The schematic includes an automatic reset/boot circuit (managed via `DTR`/`RTS` on the USB-UART bridge) so you do not need to hold `BOOT`/`RST` manually for every upload.

### Buttons & Status Indicators
* **Control Buttons:**
  * **RST:** Triggers a hardware system reset.
  * **BOOT (`GPIO 0`):** Enters standby download mode when held LOW during reset (hold `BOOT` and tap `RST`).
* **Hardware LEDs:**
  * **PWR:** Red LED indicating 3.3 V rail activity.
  * **TX / RX:** Blinking LEDs wired to the `CH343P` bridge indicating UART serial traffic.
  * **RGB LED (WS2812):** Connected to **`GPIO 48`** on v1.0 boards. Some third-party pinout diagrams incorrectly label this as `GPIO 47`. On official DevKitC-1 **v1.1** revisions, Espressif relocated the RGB LED to **`GPIO 38`** — override `IndicatorLed::PIN_RGB` in `hal/board.hpp` if using a v1.1 board.

### Hardware Customization (Soldering Required)
* **5 V Power Output:** By default, the `5Vin` pin is an **input only** (blocked by backflow protection). To enable **5 V Output** (for powering external displays/sensors from USB), **solder a short circuit** across the **`IN-OUT`** jumper pads.
* **External RGB Bypass:** To drive an external LED strip on `GPIO 48` without lighting the onboard WS2812, remove the **`0R` (zero-ohm) resistor (`R3`)** to disconnect the internal data trace.

### Peripheral Interfaces & External Displays
* **Capacitive Touch Sensors:** Exposes **14 touch-sensing GPIOs** (`TOUCH1`–`TOUCH14`) on `GPIO 1`–`14`.
* **I2C vs. QSPI Pin Overlap:** `Esp32S3DevKitC` sets `I2CConfig::PIN_SDA = GPIO_NUM_8` and `I2CConfig::PIN_SCL = GPIO_NUM_9`. Because `GPIO 9` is also the default `FSPIHD` (`SpiBus::PIN_QSPI_SDA_3`) IOMUX pin, remap I2C if you use 4-bit QSPI on SPI2.
* **Adafruit 1.2" 4-Digit 7-Segment Display (`halpp::I2C7Seg` / HT16K33):**
  * **Power:** Connect to the 5 V rail (requires the `IN-OUT` 5 V output jumper mod or an external 5 V supply).
  * **Revision Note:** Adafruit backpacks revised after **June 30, 2023** include an onboard **5 V boost converter** and **level shifters**, allowing them to run directly off 3.3 V power and logic while still reaching full LED brightness.
  * **I2C Address:** Selectable 7-bit addresses from **`0x70`–`0x77`** (`halpp::detail::SharedDefaults::Display7Seg::I2C_ADDRESS` defaults to `0x70`).
