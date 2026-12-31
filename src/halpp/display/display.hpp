/**
 * @file display.hpp
 * @brief Universal base class for esp_lcd compatible displays.
 */

#pragma once

#include <atomic>
#include <cstdint>
#include <esp_lcd_types.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <optional>

#include "espbase/esp_result.hpp"
#include "espbase/gpio.hpp"
#include "halpp/display/display_base.hpp"

struct _lv_display_t;
typedef struct _lv_display_t lv_display_t;

namespace halpp {

enum class BacklightState {
  Off = 0,
  On = 1,
};

class Display : public DisplayBase {
 public:
  static Display& instance();
  static EspResult<> init_default();
  static EspResult<> deinit_default() { return instance().reset(); }

  virtual EspResult<> begin() = 0;
  virtual ~Display() { reset(); }

  struct Config {
    esp_lcd_panel_io_handle_t io_handle = nullptr;
    uint16_t width = 0;
    uint16_t height = 0;
    uint8_t bits_per_pixel = 0;
    bool owns_io_handle = false;
    bool owns_spi_bus = false;
  };

  /** Optional: call early before init_default() to overlap the 120ms EXIO reset wait with other boot work. */
  EspResult<> trigger_hardware_reset();
  void wait_for_hardware_ready();

  virtual bool is_initialized() const { return panel_handle_ != nullptr; }
  bool is_lvgl_flushing() const { return is_flushing_.load(std::memory_order_acquire); }
  void ensure_flushed() { xSemaphoreTake(flush_sem_, portMAX_DELAY); }
  void begin_direct();
  void wait_for_te(uint32_t timeout_ms = 25);

  EspResult<> init_lvgl(void (*on_screen_timer_tick)() = nullptr);
  // Synchronously renders dirty LVGL areas and waits for the final DMA chunk to hit panel GRAM.
  virtual void refresh_now();
  lv_display_t* get_lv_display() const { return lv_display_; }
  esp_lcd_panel_io_handle_t get_io_handle() const { return config_.io_handle; }
  esp_lcd_panel_handle_t get_panel_handle() const { return panel_handle_; }

  uint16_t width() const { return config_.width; }
  uint16_t height() const { return config_.height; }

  // --- Universal Drawing Primitives ---
  virtual EspResult<> reset();
  EspResult<> set_display_state(bool on);
  EspResult<> set_idle_mode(bool idle);
  virtual EspResult<> set_sleep(bool sleep);
  EspResult<> invert(bool inverted);
  virtual EspResult<> mirror(bool mirror_x, bool mirror_y);
  EspResult<> swap_xy(bool swap);

  // Fills a rectangle safely using a fixed-size DMA chunking buffer
  EspResult<> fill_rect(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h, uint32_t color);
  EspResult<> clear();

  virtual uint8_t get_backlight() const;
  virtual EspResult<> set_backlight(BacklightState state, uint8_t brightness, int fade_ms = 500);

  // Virtualized so subclasses can intercept and transpose raw data (like SSD1306)
  virtual EspResult<> draw_bitmap(int x_start, int y_start, int width, int height,
                                  const void* color_data, uint32_t stride_bytes = 0);

  virtual EspResult<> draw_bitmap_2d(int x_start, int y_start, int width, int height,
                                     const void* color_data, size_t src_width, size_t src_height,
                                     int src_x_start, int src_y_start, int src_crop_width,
                                     int src_crop_height);

  // New hook for LVGL indexed formats (cleanly separates the ARGB8888 palette from the pixels)
  virtual EspResult<> draw_indexed_bitmap(int x_start, int y_start, int width, int height,
                                          const void* pixel_data, const void* palette,
                                          uint32_t stride_bytes = 0);

  // Optional hook for subclasses to inject hardware-specific LVGL events (like coordinate rounding)
  virtual void on_lvgl_init(lv_display_t* disp);

  static bool on_color_trans_done(esp_lcd_panel_io_handle_t panel_io,
                                  esp_lcd_panel_io_event_data_t* edata, void* user_ctx);
  static void on_te_irq(void* arg);

 protected:
  constexpr Display() = default;
  explicit Display(Config config) : config_(config) {}

  // Signals LVGL flush completion from synchronous RAM-buffered subclasses (e.g. e-Paper).
  void notify_flush_ready();
  SemaphoreHandle_t flush_sem() const { return flush_sem_; }

  Config config_;
  esp_lcd_panel_handle_t panel_handle_ = nullptr;
  lv_display_t* lv_display_ = nullptr;

 private:
  void init_te();

  uint64_t hardware_ready_time_us_ = 0;
  // Synchronization primitives for direct-display operations.
  SemaphoreHandle_t flush_sem_ = nullptr;
  SemaphoreHandle_t te_sem_ = nullptr;
  std::optional<GpioIsr> te_irq_;
  bool waiting_for_frame_start_ = true;
  bool next_flush_is_last_ = false;
  std::atomic<bool> is_flushing_{false};

  // Non-copyable, non-movable, so we can pass `this` as user_ctx.
  Display(const Display&) = delete;
  Display& operator=(const Display&) = delete;
  Display(Display&& other) = delete;
  Display& operator=(Display&& other) = delete;
};

}  // namespace halpp