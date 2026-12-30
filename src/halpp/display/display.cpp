#include "halpp/display/display.hpp"

#include <algorithm>
#include <cstring>
#include <esp_heap_caps.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_timer.h>
#include <lvgl.h>
#include <mutex>
#include <optional>

#include "espbase/main_loop_task.hpp"
#include "espbase/pm_lock.hpp"
#include "espbase/yielding_task.hpp"
#include "halpp/config.hpp"
#include "halpp/display/custom_rgb565_swap.hpp"
#include "halpp/display/generic_display.hpp"  // needed for the default in config_defaults.hpp
#include "halpp/display/i2c_init.hpp"
#include "halpp/display/spi_init.hpp"
#if __has_include(<esp_io_expander.h>)
#include "halpp/exio/exio.hpp"
#endif

static constexpr char TAG[] = "halpp::Display";

using LVGLConfig = halpp::config::lvgl;

// LVGL is global, so no point putting these on the Display instance. They are shared across all
// displays.
static std::recursive_mutex lvgl_mutex;
static uint32_t lvgl_lock_depth = 0;  // Guarded exclusively by lvgl_mutex.

using LVGLTaskType = std::conditional_t<  //
    LVGLConfig::USE_MAIN_LOOP,            //
    MainLoopTask<int>,                    //
    YieldingTask<int> >;

static constinit LVGLTaskType lvgl_task;
static constinit PmLock lvgl_cpu_lock{PmLock::CpuFreqMax};
static constinit auto lvgl_task_config = []() {
  if constexpr (LVGLConfig::USE_MAIN_LOOP) {
    return MainLoopTaskConfig{.name = "lvgl_task"};
  } else {
    return TaskConfig{
        .name = "lvgl_task",
        .stack_size = LVGLConfig::TASK_STACK_SIZE,
        .priority = LVGLConfig::TASK_PRIORITY,
        .core_id = LVGLConfig::TASK_CORE_ID,
    };
  }
}();

static void (*on_screen_timer_tick)() = nullptr;
static std::optional<uint32_t> lvgl_step_function(LVGLTaskType&) {
  ScopedPmLock cpu_boost(lvgl_cpu_lock);
  std::lock_guard lock(lvgl_mutex);
  // Treat the step itself as an outer lock so any Display::Guard acquired inside an LVGL
  // callback does not spuriously re-notify lvgl_task; lv_timer_handler() returns the next delay.
  ++lvgl_lock_depth;

  if (on_screen_timer_tick) on_screen_timer_tick();
  uint32_t delay_ms = lv_timer_handler();
  --lvgl_lock_depth;
  if (delay_ms == LV_NO_TIMER_READY) return std::nullopt;
  return delay_ms;
}

namespace halpp {

constinit DisplayBase::DisplayLock DisplayBase::mutex;

Display& Display::instance() {
  // This is DisplayType -- not Display -- so we can't use DefaultInstance here :/.
  static std::optional<config::Display::DisplayType> inst;
  if (!inst) inst.emplace();
  return *inst;
}

EspResult<> Display::trigger_hardware_reset() {
#if __has_include(<esp_io_expander.h>)
  constexpr uint32_t reset_mask = config::Touch::PIN_MASK_RESET | config::Display::PIN_MASK_RESET;
  if constexpr (reset_mask != 0) {
    if (EspError err = Exio::init_default()) {
      return err.log(TAG, "Failed to initialize EXIO for hardware reset");
    }
    Exio& exio = Exio::default_instance();

    // Pull reset lines LOW simultaneously
    if (EspError err = exio.write_pins(reset_mask, 0x00)) return err;

    // Wait the required 10ms hardware reset pulse
    vTaskDelay(pdMS_TO_TICKS(10));

    // Push reset lines HIGH to wake up the chips
    if (EspError err = exio.write_pins(reset_mask, reset_mask)) return err;

    // Mark the future time when the 120ms hardware boot finishes
    hardware_ready_time_us_ = esp_timer_get_time() + (120ULL * 1000ULL);
  }
#endif
  return ESP_OK;
}

void Display::wait_for_hardware_ready() {
#if __has_include(<esp_io_expander.h>)
  constexpr uint32_t reset_mask = config::Touch::PIN_MASK_RESET | config::Display::PIN_MASK_RESET;
  if constexpr (reset_mask != 0) {
    if (hardware_ready_time_us_ == 0) {
      trigger_hardware_reset().log_error(TAG, "Hardware reset failed");
    }
    uint64_t now = esp_timer_get_time();
    if (now < hardware_ready_time_us_) {
      uint32_t remaining_ms = static_cast<uint32_t>((hardware_ready_time_us_ - now) / 1000);
      ESP_LOGI(TAG, "Yielding for %lu ms while screen wakes up...", remaining_ms);
      vTaskDelay(pdMS_TO_TICKS(remaining_ms));
    } else {
      ESP_LOGI(TAG, "Screen hardware already ready, proceeding with init...");
    }
  }
#endif
}

EspResult<> Display::init_default() {
  auto& inst = instance();
  if (inst.is_initialized()) return ESP_OK;

  inst.wait_for_hardware_ready();

  if constexpr (config::Display::I2C_ADDRESS != 0x00) {
    auto config = init_i2c_display(&inst);
    if (!config) return config.strip().log_error(TAG, "init_i2c_display");
    inst.config_ = *config;
  } else {
    auto config = init_spi_display(&inst);
    if (!config) return config.strip().log_error(TAG, "init_spi_display");
    inst.config_ = *config;
  }

  if (EspError err = inst.begin()) return err;
  inst.init_te();
  return ESP_OK;
}

void Display::init_te() {
  if constexpr (config::Display::PIN_TEARING_EFFECT != GPIO_NUM_NC) {
    if (te_irq_) return;
    if (!te_sem_) {
      te_sem_ = xSemaphoreCreateBinary();
      if (!te_sem_) {
        ESP_LOGE(TAG, "Failed to create TE semaphore");
        return;
      }
    }
    te_irq_.emplace(config::Display::PIN_TEARING_EFFECT);
    if (EspError err = te_irq_->attach({.intr = GPIO_INTR_POSEDGE, .pull = GPIO_FLOATING},
                                       &Display::on_te_irq, this)) {
      te_irq_.reset();
      err.log(TAG, "Failed to attach TE interrupt");
    }
  }
}

IRAM_ATTR void Display::on_te_irq(void* arg) {
  Display* display = static_cast<Display*>(arg);
  if (!display || !display->te_sem_) return;
  BaseType_t need_yield = pdFALSE;
  xSemaphoreGiveFromISR(display->te_sem_, &need_yield);
  if (need_yield == pdTRUE) {
    portYIELD_FROM_ISR();
  }
}

void Display::wait_for_te(uint32_t timeout_ms) {
  if (!te_sem_) return;
  xSemaphoreTake(te_sem_, 0);  // Clear any stale pulse from before this frame.
  xSemaphoreTake(te_sem_, pdMS_TO_TICKS(timeout_ms));
}

void Display::begin_direct() {
  if (!flush_sem_) {
    flush_sem_ = xSemaphoreCreateBinary();
  }
}

void DisplayBase::DisplayLock::lock() {
  lvgl_mutex.lock();
  ++lvgl_lock_depth;
}

void DisplayBase::DisplayLock::unlock() {
  const bool outermost = (--lvgl_lock_depth == 0);
  lvgl_mutex.unlock();
  if (outermost) {
    DisplayBase::notify();  // Notify the LVGL task once the outermost guard releases
  }
}

void DisplayBase::notify() {
  lvgl_task.notify();
}

void Display::notify_flush_ready() {
  if (lv_display_) {
    if (next_flush_is_last_) {
      is_flushing_.store(false, std::memory_order_release);
      next_flush_is_last_ = false;
    }
    lv_display_flush_ready(lv_display_);
  }
}

// static
// --- LVGL 9 ISR Callback ---
IRAM_ATTR bool Display::on_color_trans_done(esp_lcd_panel_io_handle_t /*panel_io*/,
                                            esp_lcd_panel_io_event_data_t* /*edata*/,
                                            void* user_ctx) {
  Display* display = static_cast<Display*>(user_ctx);
  if (!display) return false;
  if (display->lv_display_ && display->is_flushing_.load(std::memory_order_acquire)) {
    lv_display_flush_ready(display->lv_display_);
    if (display->next_flush_is_last_) {
      display->is_flushing_.store(false, std::memory_order_release);
      display->next_flush_is_last_ = false;
    }
  }
  if (display->flush_sem_) {
    BaseType_t need_yield = pdFALSE;
    xSemaphoreGiveFromISR(display->flush_sem_, &need_yield);
    return need_yield == pdTRUE;
  }
  return false;
}

static uint32_t halpp_lvgl_tick_cb(void) {
  // Explicitly cast to uint32_t to leverage LVGL's internal math for safe unsigned wrapping.
  return static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);
}

// --- LVGL 9 Initialization ---
EspResult<> Display::init_lvgl(void (*on_screen_timer_tick_cb)()) {
  ::on_screen_timer_tick = on_screen_timer_tick_cb;
  if (!is_initialized()) return ESP_ERR_INVALID_STATE;
  if (lv_display_) return ESP_OK;  // Already initialized

  // Defensively ensure the LVGL core is initialized.
  if (!lv_is_initialized()) lv_init();
  lv_tick_set_cb(halpp_lvgl_tick_cb);

  // 1. Calculate Buffer Size dynamically via halpp_board.hpp overrides
  constexpr size_t LVGL_OVERHEAD = 128;  // sizeof(lv_draw_buf_t)
  const uint32_t pixels_per_screen = config_.width * config_.height;
  const uint32_t buffer_pixels =
      (pixels_per_screen + LVGLConfig::BUFFER_FRACTION - 1) / LVGLConfig::BUFFER_FRACTION;
  const size_t buffer_bytes = (buffer_pixels * config_.bits_per_pixel + 7) / 8 + LVGL_OVERHEAD;

  // 2. Allocate LVGL draw buffer(s) (internal DMA RAM by default; optional PSRAM for e-Paper)
  constexpr uint32_t alloc_caps =
      LVGLConfig::USE_PSRAM_BUFFER ? MALLOC_CAP_SPIRAM : (MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  void* buf1 = heap_caps_aligned_alloc(32, buffer_bytes, alloc_caps);
  void* buf2 = nullptr;

  if (LVGLConfig::DOUBLE_BUFFERED) {
    buf2 = heap_caps_aligned_alloc(32, buffer_bytes, alloc_caps);
  }

  if (!buf1 || (LVGLConfig::DOUBLE_BUFFERED && !buf2)) {
    ESP_LOGE(TAG, "Failed to allocate LVGL DMA buffers!");
    return ESP_ERR_NO_MEM;
  }

  // 3. Create LVGL 9 Display Object
  lv_display_ = lv_display_create(config_.width, config_.height);
  if (!lv_display_) return ESP_ERR_NO_MEM;

  // Link our C++ class instance to the LVGL object
  lv_display_set_user_data(lv_display_, this);

  // 4. Dynamically set color format based on our hardware config
  if (config_.bits_per_pixel == 1) {
    // Perfect for SSD1306! Tells LVGL to pack pixels into 1-bit boundaries.
    lv_display_set_color_format(lv_display_, LV_COLOR_FORMAT_I1);
  } else if (config_.bits_per_pixel == 16) {
    // Don't set LV_COLOR_FORMAT_RGB565_SWAPPED here: lv_canvas is buggy with that format and
    // lv_display_set_color_format advises to use lv_draw_sw_rgb565_swap in the flush_cb instead.
    lv_display_set_color_format(lv_display_, LV_COLOR_FORMAT_RGB565);
  } else {
    ESP_LOGW(TAG, "Unsupported BPP for LVGL auto-config");
  }

  on_lvgl_init(lv_display_);  // Hook for subclasses.

  // 5. Assign buffers (LVGL 9 expects size in BYTES, not pixels!)
  lv_display_set_buffers(lv_display_, buf1, buf2, buffer_bytes, LV_DISPLAY_RENDER_MODE_PARTIAL);

  // 6. Set up the flush callback using the new v9 signature
  if (!flush_sem_) {
    flush_sem_ = xSemaphoreCreateBinary();
  }
  lv_display_set_flush_cb(
      lv_display_, [](lv_display_t* disp, const lv_area_t* area, uint8_t* px_map) {
        Display* display = static_cast<Display*>(lv_display_get_user_data(disp));
        const bool is_last = lv_display_flush_is_last(disp);
        display->is_flushing_.store(true, std::memory_order_release);
        display->next_flush_is_last_ = is_last;

        if (display->waiting_for_frame_start_) {
          display->wait_for_te();
          display->waiting_for_frame_start_ = false;
        }
        if (is_last) {
          display->waiting_for_frame_start_ = true;
        }

        const int w = area->x2 - area->x1 + 1;
        const int h = area->y2 - area->y1 + 1;

        lv_color_format_t cf = lv_display_get_color_format(disp);
        uint32_t lv_stride = lv_draw_buf_width_to_stride(w, cf);
        size_t palette_bytes = 0;
        // Isolate LVGL 9's palette header based on the exact Indexed format
        // LVGL prepends ARGB8888 (4-byte) colors for every indexed state
        switch (cf) {
          case LV_COLOR_FORMAT_I1:
            palette_bytes = 2 * 4;
            break;
          case LV_COLOR_FORMAT_I2:
            palette_bytes = 4 * 4;
            break;
          case LV_COLOR_FORMAT_I4:
            palette_bytes = 16 * 4;
            break;
          case LV_COLOR_FORMAT_I8:
            palette_bytes = 256 * 4;
            break;
          default:
            break;
        }

        EspResult<> res;
        if (palette_bytes > 0) {
          const uint8_t* palette = px_map;
          const uint8_t* pixels = px_map + palette_bytes;  // Cleanly advance past the header
          res = display->draw_indexed_bitmap(area->x1, area->y1, w, h, pixels, palette, lv_stride);
        } else {
          if constexpr (config::lvgl::USE_RGB565_SWAPPED) {
            uint32_t px_count = lv_area_get_width(area) * lv_area_get_height(area);
            custom_rgb565_swap(px_map, px_count);
          }
          res = display->draw_bitmap(area->x1, area->y1, w, h, px_map, lv_stride);
        }
        if (!res) {
          ESP_LOGE(TAG, "Failed to draw LVGL area (%d,%d)-(%d,%d): %s", area->x1, area->y1,
                   area->x2, area->y2, esp_err_to_name(res.error()));
          if (is_last) {
            display->is_flushing_.store(false, std::memory_order_release);
            display->next_flush_is_last_ = false;
          }
          // Say we're ready to avoid deadlocking LVGL, even though the display is in a bad state.
          lv_display_flush_ready(display->lv_display_);
        }

        // We do NOT call lv_display_flush_ready here, because the DMA engine
        // will trigger on_color_trans_done() when the hardware actually finishes!
      });

  ESP_LOGI(TAG, "LVGL 9 Display initialized (Buffer: %u bytes)",
           static_cast<unsigned>(buffer_bytes));

  lvgl_cpu_lock.enable(true, "lvgl_cpu");
  lvgl_task.start(lvgl_task_config, nullptr, lvgl_step_function);
  return ESP_OK;
}

void Display::refresh_now() {
  if (!lv_display_) return;
  ScopedPmLock cpu_boost(lvgl_cpu_lock);
  Display::Guard lock;
  lv_refr_now(lv_display_);
  // Wait for the final async DMA transfer to finish hitting panel GRAM so callers
  // (e.g. wake_up_screen() starting a backlight fade-in) never reveal a stale frame.
  if (flush_sem_) {
    while (is_flushing_.load(std::memory_order_acquire)) {
      if (xSemaphoreTake(flush_sem_, pdMS_TO_TICKS(50)) != pdTRUE) break;
    }
  }
}

EspResult<> Display::reset() {
  te_irq_.reset();
  if (te_sem_) {
    vSemaphoreDelete(te_sem_);
    te_sem_ = nullptr;
  }
  if (flush_sem_) {
    vSemaphoreDelete(flush_sem_);
    flush_sem_ = nullptr;
  }
  waiting_for_frame_start_ = true;

  esp_err_t final_err = ESP_OK;

  if (panel_handle_) {
    final_err = esp_lcd_panel_del(panel_handle_);
    panel_handle_ = nullptr;
  }

  if (config_.owns_io_handle && config_.io_handle) {
    esp_err_t io_err = esp_lcd_panel_io_del(config_.io_handle);
    if (final_err == ESP_OK) final_err = io_err;
    config_.io_handle = nullptr;
  }

  if (config_.owns_spi_bus) {
    esp_err_t spi_err = spi_bus_free(config::SpiBus::SPI_HOST);
    if (final_err == ESP_OK) final_err = spi_err;
    config_.owns_spi_bus = false;
  }

  hardware_ready_time_us_ = 0;

  return final_err;
}

EspResult<> Display::set_display_state(bool on) {
  if (!panel_handle_) return ESP_ERR_INVALID_STATE;
  return esp_lcd_panel_disp_on_off(panel_handle_, on);
}

EspResult<> Display::set_idle_mode(bool idle) {
  if (!config_.io_handle) return ESP_ERR_INVALID_STATE;
  return [](auto fn, esp_lcd_panel_io_handle_t io, bool val) -> EspResult<> {
    if constexpr (!std::is_same_v<std::decay_t<decltype(fn)>, std::nullptr_t>) {
      return fn(io, val);
    }
    return ESP_ERR_NOT_SUPPORTED;
  }(config::Display::SET_IDLE_MODE_FUNC, config_.io_handle, idle);
}

EspResult<> Display::set_sleep(bool sleep) {
  if (!panel_handle_) return ESP_ERR_INVALID_STATE;
  return [](auto fn, esp_lcd_panel_io_handle_t io, esp_lcd_panel_handle_t panel,
            bool val) -> EspResult<> {
    if constexpr (!std::is_same_v<std::decay_t<decltype(fn)>, std::nullptr_t>) {
      return fn(io, val);
    }
    return esp_lcd_panel_disp_sleep(panel, val);
  }(config::Display::SET_SLEEP_FUNC, config_.io_handle, panel_handle_, sleep);
}

EspResult<> Display::invert(bool inverted) {
  if (!panel_handle_) return ESP_ERR_INVALID_STATE;
  return esp_lcd_panel_invert_color(panel_handle_, inverted);
}

EspResult<> Display::mirror(bool mirror_x, bool mirror_y) {
  if (!panel_handle_) return ESP_ERR_INVALID_STATE;
  return esp_lcd_panel_mirror(panel_handle_, mirror_x, mirror_y);
}

EspResult<> Display::swap_xy(bool swap) {
  if (!panel_handle_) return ESP_ERR_INVALID_STATE;
  return esp_lcd_panel_swap_xy(panel_handle_, swap);
}

EspResult<> Display::fill_rect(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h, uint32_t color) {
  if (!panel_handle_) return ESP_ERR_INVALID_STATE;

  // 1. Calculate bytes needed for a single line
  uint32_t bytes_per_line = (w * config_.bits_per_pixel + 7) / 8;
  if (bytes_per_line == 0) return ESP_ERR_INVALID_ARG;

  // 2. Allocate a temporary DMA-capable buffer (freed after all transfers complete).
  constexpr size_t MAX_BUFFER_BYTES = 4096;
  if (bytes_per_line > MAX_BUFFER_BYTES)
    return ESP_ERR_NO_MEM;  // Line is too wide for chunk buffer

  auto* chunk_buffer = static_cast<uint8_t*>(
      heap_caps_aligned_alloc(32, MAX_BUFFER_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
  if (!chunk_buffer) return ESP_ERR_NO_MEM;

  if (!flush_sem_) {
    flush_sem_ = xSemaphoreCreateBinary();
  }

  uint16_t lines_per_chunk = MAX_BUFFER_BYTES / bytes_per_line;

  // 3. Format the chunk buffer based on the display's color depth
  EspResult<> res = ESP_OK;
  if (config_.bits_per_pixel == 1) {
    uint8_t c = (color == 0) ? 0x00 : 0xFF;
    std::memset(chunk_buffer, c, MAX_BUFFER_BYTES);
  } else if (config_.bits_per_pixel == 16) {
    uint16_t* buf16 = reinterpret_cast<uint16_t*>(chunk_buffer);
    for (size_t i = 0; i < MAX_BUFFER_BYTES / 2; ++i) {
      buf16[i] = static_cast<uint16_t>(color);
    }
  } else {
    res = ESP_ERR_NOT_SUPPORTED;  // Fallback for unsupported BPP
  }

  // 4. Draw the rectangles in safe batches, waiting for each DMA transfer before freeing.
  if (res) {
    if (flush_sem_) xSemaphoreTake(flush_sem_, 0);
    for (uint16_t y = y0; y < y0 + h; y += lines_per_chunk) {
      uint16_t lines_to_draw = std::min(lines_per_chunk, static_cast<uint16_t>(y0 + h - y));
      if (EspError err = esp_lcd_panel_draw_bitmap(panel_handle_, x0, y, x0 + w, y + lines_to_draw,
                                                   chunk_buffer)) {
        res = err;
        break;
      }
      if (flush_sem_) {
        xSemaphoreTake(flush_sem_, pdMS_TO_TICKS(100));
      }
    }
  }

  heap_caps_free(chunk_buffer);
  return res;
}

EspResult<> Display::clear() {
  return fill_rect(0, 0, config_.width, config_.height, 0);
}

uint8_t Display::get_backlight() const {
  return 0;
}

EspResult<> Display::set_backlight(BacklightState, uint8_t, int) {
  return ESP_OK;
}

EspResult<> Display::draw_bitmap(int x_start, int y_start, int width, int height,
                                 const void* color_data, uint32_t /*stride_bytes*/) {
  if (!panel_handle_) return ESP_ERR_INVALID_STATE;

  // Base class expects color_data to be directly compatible with the esp_lcd driver.
  // We ignore the stride here because esp_lcd expects contiguous bounding boxes.
  return esp_lcd_panel_draw_bitmap(panel_handle_, x_start, y_start, x_start + width,
                                   y_start + height, color_data);
}

EspResult<> Display::draw_bitmap_2d(int x_start, int y_start, int width, int height,
                                    const void* color_data, size_t src_width, size_t src_height,
                                    int src_x_start, int src_y_start, int src_crop_width,
                                    int src_crop_height) {
  if (!panel_handle_) return ESP_ERR_INVALID_STATE;

  return esp_lcd_panel_draw_bitmap_2d(panel_handle_, x_start, y_start, x_start + width,
                                      y_start + height, color_data, src_width, src_height,
                                      src_x_start, src_y_start, src_x_start + src_crop_width,
                                      src_y_start + src_crop_height);
}

EspResult<> Display::draw_indexed_bitmap(int x_start, int y_start, int width, int height,
                                         const void* pixel_data, const void* /*palette*/,
                                         uint32_t stride_bytes) {
  // Default fallback: Ignore the palette and just draw the raw pixel data.
  // Subclasses that need the palette (like multi-color e-Paper) can override this!
  return draw_bitmap(x_start, y_start, width, height, pixel_data, stride_bytes);
}

void Display::on_lvgl_init(lv_display_t*) {
}

}  // namespace halpp