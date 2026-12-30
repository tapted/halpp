#pragma once

/**
 * @file jd79660.hpp
 * @brief 4-color (Black/White/Yellow/Red) 2-bpp e-Paper driver for JD79660AA panels.
 *
 * Integrates with halpp::Display and LVGL v9:
 *   - LVGL renders into an RGB565 buffer; draw_bitmap() quantizes/dithers into an internal
 *     2-bpp packed framebuffer (4 pixels/byte, MSB-first, 10 KB for 200x200) and signals LVGL
 *     immediately without stalling on SPI or the 12-20 s physical refresh.
 *   - commit() (or Display::refresh_now()) handles the full low-power panel cycle:
 *     EPD3V3_EN ON -> SPI init -> HW reset -> JD79660 init -> DMA transfer -> DRF (tickless
 *     BUSY_N interrupt wait) -> POF -> DSLP -> isolate SPI/control pins -> EPD3V3_EN OFF.
 */

#include <cstddef>
#include <cstdint>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <optional>

#include "espbase/esp_result.hpp"
#include "espbase/gpio.hpp"
#include "espbase/heap_buffer.hpp"
#include "halpp/display/display.hpp"

namespace halpp {

enum class EpdColor : uint8_t {
  Black = 0x0,
  White = 0x1,
  Yellow = 0x2,
  Red = 0x3,
};

enum class EpdRefreshMode : uint8_t {
  Standard = 0,  // Full waveform (~20 s at 23 C), best color saturation
  Fast = 1,      // Fast waveform (~12 s at 23 C) via 0xE0/0xE6/0xA5
};

enum class EpdDitherMode : uint8_t {
  Nearest = 0,         // Crisp UI/text with chroma-aware neutral gray threshold
  FloydSteinberg = 1,  // Error-diffusion dithering for gradients/photos
};

class Jd79660 : public Display {
 public:
  using Display::Display;
  ~Jd79660() override { reset(); }

  EspResult<> begin() override;
  bool is_initialized() const override { return initialized_; }
  EspResult<> reset() override;
  EspResult<> set_sleep(bool sleep) override;

  // Renders any dirty LVGL areas into the 2-bpp RAM framebuffer and commits to the physical
  // e-Paper if pixels changed since the last commit.
  void refresh_now() override;

  // Quantizes an RGB565 rectangle from LVGL into the 2-bpp RAM framebuffer (does not touch SPI).
  EspResult<> draw_bitmap(int x_start, int y_start, int width, int height, const void* color_data,
                          uint32_t stride_bytes = 0) override;

  // Direct 2-bpp framebuffer helpers (useful before LVGL or for test patterns).
  void fill_framebuffer(EpdColor color);
  void set_pixel(int x, int y, EpdColor color);
  uint32_t framebuffer_hash() const;

  // Runs a full power-gated panel refresh with the current 2-bpp RAM framebuffer.
  EspResult<> commit();
  EspResult<> commit(EpdRefreshMode mode);

  void set_refresh_mode(EpdRefreshMode mode) { refresh_mode_ = mode; }
  EpdRefreshMode refresh_mode() const { return refresh_mode_; }

  void set_dither_mode(EpdDitherMode mode) { dither_mode_ = mode; }
  EpdDitherMode dither_mode() const { return dither_mode_; }

  static EpdColor quantize_rgb888(uint8_t r, uint8_t g, uint8_t b);
  static EpdColor quantize_rgb565(uint16_t rgb565);

 private:
  EspResult<> power_on_panel();
  void power_off_panel();
  void release_spi_handles();
  void park_pins_low();

  EspResult<> send_cmd(uint8_t cmd);
  EspResult<> send_cmd_data(uint8_t cmd, const uint8_t* data, size_t len);
  EspResult<> hw_reset();
  EspResult<> init_controller(EpdRefreshMode mode);
  EspResult<> wait_busy(uint32_t timeout_ms = 35000);
  bool is_panel_idle() const;

  static void on_busy_irq(void* arg);

  HeapBuffer<uint8_t, 32> framebuffer_;
  size_t stride_bytes_ = 0;
  bool initialized_ = false;
  bool panel_powered_ = false;
  bool dirty_ = false;
  uint32_t last_committed_hash_ = 0;
  bool has_committed_ = false;

  EpdRefreshMode refresh_mode_ = EpdRefreshMode::Standard;
  EpdDitherMode dither_mode_ = EpdDitherMode::Nearest;

  SemaphoreHandle_t busy_sem_ = nullptr;
  std::optional<GpioIsr> busy_irq_;
};

}  // namespace halpp
