#pragma once

#include <atomic>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_touch.h>
#include <indev/lv_indev.h>
#include <misc/lv_types.h>
#include <optional>

#include "espbase/esp_result.hpp"
#include "espbase/gpio.hpp"
#include "espbase/pm_lock.hpp"
#include "halpp/core/default_instance.hpp"

typedef struct esp_lcd_panel_io_t* esp_lcd_panel_io_handle_t;

namespace halpp::display {

// Generic function pointer matching all esp_lcd_touch_new_i2c_* drivers
using TouchInitFn = esp_err_t (*)(const esp_lcd_panel_io_handle_t io,
                                  const esp_lcd_touch_config_t* config,
                                  esp_lcd_touch_handle_t* out_touch);

class Touch : public halpp::DefaultInstance<Touch> {
 public:
  constexpr Touch() = default;
  ~Touch();

  Touch(const Touch&) = delete;
  Touch& operator=(const Touch&) = delete;

  static EspResult<> init_default(TouchInitFn driver_init_fn, void (*on_screen_touched)()) {
    std::lock_guard<std::mutex> lock(default_mutex());
    return emplace_default_instance(lock).begin(driver_init_fn, on_screen_touched);
  }

  static EspResult<> init_default(void (*on_screen_touched)() = nullptr) {
    std::lock_guard<std::mutex> lock(default_mutex());
    return emplace_default_instance(lock).begin(on_screen_touched);
  }

  // Initializes the I2C IO, Touch Controller, and LVGL Input Device.
  // `on_screen_touched` is called from the main loop when a touch event is detected OR if
  // config::lvgl::USE_MAIN_LOOP is false, it is called directly from the ISR context (without
  // asking lvgl to read the input device).
  EspResult<> begin(TouchInitFn driver_init_fn, void (*on_screen_touched)());
  EspResult<> begin(void (*on_screen_touched)() = nullptr);
  EspResult<> reset();

  // Forces LVGL to read the touch data if an event is pending
  void maybe_indev_read();

  // Toggle this when the screen goes to sleep so LVGL stops polling I2C and inputs are ignored
  void set_enabled(bool enabled);

 private:
  esp_lcd_panel_io_handle_t io_handle_ = nullptr;
  esp_lcd_touch_handle_t touch_handle_ = nullptr;
  lv_indev_t* lv_indev_ = nullptr;
  std::optional<GpioIsr> irq_;
  PmLock cpu_lock_{PmLock::CpuFreqMax};
  void (*on_screen_touched)() = nullptr;

  volatile bool irq_fired_ = false;
  std::atomic<bool> task_pending_ = false;
  bool is_touching_ = false;
  bool is_enabled_ = true;
  bool ignore_until_release_ = false;  // Prevents phantom clicks when waking up
  uint8_t consecutive_i2c_errors_ = 0;

  static void lvgl_read_cb(lv_indev_t* indev, lv_indev_data_t* data);
  static void on_irq(void* arg);
};

}  // namespace halpp::display