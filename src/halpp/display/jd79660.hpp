#pragma once

/**
 * @file jd79660.hpp
 * @brief 4-color (Black/White/Yellow/Red) 2-bpp e-Paper driver for JD79660AA panels.
 *
 * Integrates with halpp::Display and LVGL v9:
 *   - LVGL renders into an RGB565 buffer; draw_bitmap() quantizes/dithers into an internal
 *     2-bpp packed staging framebuffer (4 pixels/byte, MSB-first, 10 KB for 200x200) and signals
 *     LVGL immediately without stalling on SPI or the 12-20 s physical refresh.
 *   - Physical panel refreshes run on a dedicated low-priority FreeRTOS worker task (`epd_commit`)
 *     that snapshots the latest frame into a private 10 KB DMA buffer and executes the full
 *     power-gated cycle without blocking main_loop or holding Display::Guard:
 *     EPD3V3_EN ON -> SPI init -> HW reset -> JD79660 init -> DMA transfer -> DRF (tickless
 *     BUSY_N interrupt wait) -> POF -> DSLP -> isolate SPI/control pins -> EPD3V3_EN OFF.
 *   - Multiple rapid updates while a refresh is in flight automatically coalesce into the newest
 *     pending frame. The last committed framebuffer hash is persisted in RTC_DATA_ATTR across
 *     deep sleep so unchanged screens skip redundant physical refreshes.
 */

#include <cstddef>
#include <cstdint>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <mutex>
#include <optional>
#include <span>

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
  Fast = 1,      // Fast waveform (~12-17 s at 23 C) via 0xE0/0xE6/0xA5
};

enum class EpdDitherMode : uint8_t {
  Nearest = 0,         // Crisp UI/text with chroma-aware neutral gray threshold
  FloydSteinberg = 1,  // Error-diffusion dithering for gradients/photos
};

// Border waveform color (R50H CDI VBD[2:0] with DDX=1, CDI[3:0]=0111 -> 10 hsync).
enum class EpdBorder : uint8_t {
  Black = 0x0,     // CDI = 0x17 (VBD=000)
  White = 0x1,     // CDI = 0x37 (VBD=001) — panel default
  Yellow = 0x2,    // CDI = 0x57 (VBD=010)
  Red = 0x3,       // CDI = 0x77 (VBD=011)
  Floating = 0x4,  // CDI = 0x97 (VBD=100, Hi-Z border)
};

// PLL clock frame-rate setting (R30H): Dynamic (0x08, default) or fixed Hz (Dyna=0).
enum class EpdPllRate : uint8_t {
  Dynamic = 0x08,  // Default: Dyna=1 (MTP LUT controls frame rate)
  Hz12_5 = 0x00,
  Hz25 = 0x01,
  Hz50 = 0x02,
  Hz65 = 0x03,
  Hz75 = 0x04,
  Hz85 = 0x05,
  Hz100 = 0x06,
  Hz120 = 0x07,  // Experimental max fixed scan clock
};

// Partial refresh policy for R83H (PTL):
//   Off    : Always refresh the full panel.
//   Auto   : Diff the target 2-bpp framebuffer against the last physically committed panel
//            contents and refresh only the 4-pixel-aligned bounding box of changed pixels
//            (falls back to full-panel refresh on cold boot/wake, mirror/border change, or
//            when force=true).
//   Manual : Always use the explicit window set via set_partial_window().
enum class EpdPartialMode : uint8_t {
  Off = 0,
  Auto = 1,
  Manual = 2,
};

// Partial window (R83H PTL). X bounds align to 4-pixel (1-byte) boundaries.
struct EpdPartialWindow {
  uint16_t x_start = 0;  // Inclusive, aligned down to multiple of 4
  uint16_t x_end = 0;    // Inclusive, aligned up to (4k + 3)
  uint16_t y_start = 0;  // Inclusive
  uint16_t y_end = 0;    // Inclusive
  bool enabled = false;
};

class Jd79660 : public Display {
 public:
  using Display::Display;
  ~Jd79660() override { reset(); }

  EspResult<> begin() override;
  bool is_initialized() const override { return initialized_; }
  EspResult<> reset() override;
  EspResult<> set_sleep(bool sleep) override;
  // Hardware X/Y scan mirroring via R00H (PSR) SHL (bit 2) and UD (bit 3).
  // Initialized from config::Display::{MIRROR_X, MIRROR_Y}; takes effect on next commit.
  EspResult<> mirror(bool mirror_x, bool mirror_y) override;

  // Renders dirty LVGL areas into the staging framebuffer, submits to the commit worker, and
  // blocks until the physical refresh (if pixels changed) finishes.
  void refresh_now() override;

  // Renders dirty LVGL areas into the staging framebuffer and submits an asynchronous commit
  // on the background `epd_commit` worker task without blocking the caller (e.g. main_loop).
  // If a refresh is already in flight, newer submissions coalesce into the latest frame.
  EspResult<> refresh_async(bool force = false);
  EspResult<> refresh_async(EpdRefreshMode mode, bool force = false);

  // Blocks until any in-flight or pending asynchronous commit completes.
  void wait_for_commit();
  bool is_committing() const;

  // Quantizes an RGB565 rectangle from LVGL into the 2-bpp staging framebuffer (no SPI I/O).
  EspResult<> draw_bitmap(int x_start, int y_start, int width, int height, const void* color_data,
                          uint32_t stride_bytes = 0) override;

  // Direct 2-bpp staging framebuffer helpers (useful before LVGL or for test patterns).
  void fill_framebuffer(EpdColor color);
  void set_pixel(int x, int y, EpdColor color);
  uint32_t framebuffer_hash() const;

  // Submits the current staging framebuffer and waits for completion.
  EspResult<> commit(bool force = false);
  EspResult<> commit(EpdRefreshMode mode, bool force = false);

  // Non-blocking submission of the current staging framebuffer to the worker task.
  EspResult<> commit_async(bool force = false);
  EspResult<> commit_async(EpdRefreshMode mode, bool force = false);

  void set_refresh_mode(EpdRefreshMode mode) { refresh_mode_ = mode; }
  EpdRefreshMode refresh_mode() const { return refresh_mode_; }

  void set_dither_mode(EpdDitherMode mode) { dither_mode_ = mode; }
  EpdDitherMode dither_mode() const { return dither_mode_; }

  // Border color programmed via R50H (CDI) on the next commit (defaults to EpdBorder::White).
  void set_border(EpdBorder border);
  EpdBorder border() const;

  // Experimental PLL frame-rate override (R30H). Default is EpdPllRate::Dynamic (0x08).
  void set_pll_rate(EpdPllRate rate);
  EpdPllRate pll_rate() const;

  // Experimental 0xE6 (TSSET) forced-temperature byte used in EpdRefreshMode::Fast (default 0x5D).
  void set_fast_temp_code(uint8_t code);
  uint8_t fast_temp_code() const;

  // Partial refresh policy (defaults to EpdPartialMode::Auto).
  void set_partial_mode(EpdPartialMode mode);
  EpdPartialMode partial_mode() const;
  void set_auto_partial(bool enabled) {
    set_partial_mode(enabled ? EpdPartialMode::Auto : EpdPartialMode::Off);
  }

  // Explicit partial window (R83H PTL). Switches partial mode to EpdPartialMode::Manual.
  // Clamped to panel bounds & 4-pixel X alignment.
  void set_partial_window(uint16_t x, uint16_t y, uint16_t w, uint16_t h);
  void clear_partial_window();
  EpdPartialWindow partial_window() const;

  // Duration of the most recent physical e-Paper commit in milliseconds (0 if none yet).
  uint32_t last_commit_duration_ms() const;

  static EpdColor quantize_rgb888(uint8_t r, uint8_t g, uint8_t b);
  static EpdColor quantize_rgb565(uint16_t rgb565);

 private:
  static constexpr EventBits_t kIdleBit = (1U << 0);
  static constexpr EventBits_t kStoppedBit = (1U << 1);

  struct CommitOptions {
    EpdRefreshMode mode = EpdRefreshMode::Standard;
    EpdBorder border = EpdBorder::White;
    EpdPllRate pll = EpdPllRate::Dynamic;
    EpdPartialMode partial_mode = EpdPartialMode::Auto;
    EpdPartialWindow partial{};
    uint8_t fast_temp_code = 0x5D;
    bool mirror_x = false;
    bool mirror_y = false;
  };

  EspResult<> ensure_worker_started();
  void stop_worker();
  static void worker_entry(void* arg);
  void worker_loop();

  std::optional<EpdPartialWindow> compute_diff_window(std::span<const uint8_t> old_fb,
                                                      std::span<const uint8_t> new_fb) const;
  bool is_full_panel_window(const EpdPartialWindow& win) const;

  EspResult<> commit_buffer_blocking(std::span<const uint8_t> tx_data, const CommitOptions& opts);

  EspResult<> power_on_panel();
  void power_off_panel();
  void release_spi_handles();
  void park_pins_low();

  EspResult<> send_cmd(uint8_t cmd);
  EspResult<> send_cmd_data(uint8_t cmd, const uint8_t* data, size_t len);
  EspResult<> hw_reset();
  EspResult<> init_controller(const CommitOptions& opts);
  EspResult<> wait_busy(uint32_t timeout_ms = 35000);
  bool is_panel_idle() const;

  static uint32_t hash_buffer(std::span<const uint8_t> buf, uint8_t panel_cfg_tag = 0);
  static uint8_t pack_panel_cfg_tag(const CommitOptions& opts);
  static void on_busy_irq(void* arg);

  // 2-bpp framebuffers (10 KB each for 200x200):
  //   staging_fb_   : written by LVGL / draw_bitmap() (PSRAM / default heap)
  //   pending_fb_   : latest coalesced snapshot waiting for worker (PSRAM / default heap)
  //   inflight_fb_  : full-frame snapshot currently being committed by worker (PSRAM / default heap)
  //   committed_fb_ : exact 2-bpp pixels physically on the glass (PSRAM / default heap)
  //   tx_fb_        : active DMA buffer streamed over SPI by worker (internal DMA SRAM)
  HeapBuffer<uint8_t> staging_fb_;
  HeapBuffer<uint8_t> pending_fb_;
  HeapBuffer<uint8_t> inflight_fb_;
  HeapBuffer<uint8_t> committed_fb_;
  HeapBuffer<uint8_t, 32> tx_fb_;
  size_t stride_bytes_ = 0;

  bool initialized_ = false;
  bool panel_powered_ = false;

  EpdRefreshMode refresh_mode_ = EpdRefreshMode::Standard;
  EpdDitherMode dither_mode_ = EpdDitherMode::Nearest;

  mutable std::mutex commit_mtx_;
  EpdBorder border_ = EpdBorder::White;
  EpdPllRate pll_rate_ = EpdPllRate::Dynamic;
  EpdPartialMode partial_mode_ = EpdPartialMode::Auto;
  EpdPartialWindow partial_window_{};
  uint8_t fast_temp_code_ = 0x5D;
  bool mirror_x_ = false;
  bool mirror_y_ = false;
  bool has_pending_ = false;
  bool pending_force_ = false;
  CommitOptions pending_opts_{};
  uint32_t pending_hash_ = 0;
  bool committing_ = false;
  bool worker_stop_ = false;
  uint32_t last_committed_hash_ = 0;
  uint32_t last_commit_ms_ = 0;
  bool has_committed_ = false;
  bool has_committed_fb_ = false;
  uint8_t last_committed_cfg_tag_ = 0;
  EspResult<> last_commit_result_ = ESP_OK;

  TaskHandle_t worker_task_ = nullptr;
  SemaphoreHandle_t worker_sem_ = nullptr;
  EventGroupHandle_t state_events_ = nullptr;

  SemaphoreHandle_t busy_sem_ = nullptr;
  std::optional<GpioIsr> busy_irq_;
};

}  // namespace halpp
