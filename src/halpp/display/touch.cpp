#if __has_include(<esp_lcd_touch.h>)
#include "halpp/display/touch.hpp"

#include <cstring>
#include <esp_log.h>
#include <hal/gpio_types.h>
#include <type_traits>

#include "espbase/main_loop.hpp"
#include "halpp/config.hpp"
#include "halpp/display/display.hpp"
#include "halpp/i2c/i2c_master.hpp"
#if __has_include(<esp_io_expander.h>)
#include "halpp/exio/exio.hpp"
#endif

using halpp::config;

static constexpr const char TAG[] = "TOUCH";

namespace Config {
constexpr uint16_t MAX_X = config::Display::WIDTH - 1;
constexpr uint16_t MAX_Y = config::Display::HEIGHT - 1;
constexpr bool SWAP_XY = config::Display::SWAP_XY;
constexpr bool MIRROR_X = config::Display::MIRROR_X;
constexpr bool MIRROR_Y = config::Display::MIRROR_Y;
}  // namespace Config

namespace {

bool reset_touch_via_exio() {
#if __has_include(<esp_io_expander.h>)
  if constexpr (config::Touch::PIN_MASK_RESET != 0) {
    if (!halpp::Exio::init_default()) return false;
    auto& exio = halpp::Exio::default_instance();
    exio.write_pins(config::Touch::PIN_MASK_RESET, 0x00).log_error(TAG, "TP_RST low");
    vTaskDelay(pdMS_TO_TICKS(10));
    exio.write_pins(config::Touch::PIN_MASK_RESET, config::Touch::PIN_MASK_RESET)
        .log_error(TAG, "TP_RST high");
    vTaskDelay(pdMS_TO_TICKS(50));
    return true;
  }
#endif
  return false;
}

}  // namespace

namespace halpp::display {

Touch::~Touch() {
  reset();
}

EspResult<void> Touch::begin(void (*on_screen_touched)()) {
  if constexpr (std::is_same_v<std::decay_t<decltype(config::Touch::NEW_TOUCH_FUNC)>,
                               std::nullptr_t>) {
    ESP_LOGE(TAG, "No NEW_TOUCH_FUNC defined in halpp::config::Touch");
    return ESP_ERR_NOT_SUPPORTED;
  } else {
    return begin(config::Touch::NEW_TOUCH_FUNC, on_screen_touched);
  }
}

EspResult<void> Touch::begin(TouchInitFn driver_init_fn, void (*on_screen_touched)()) {
  if (touch_handle_ || lv_indev_) return ESP_OK;
  this->on_screen_touched = on_screen_touched;

  ESP_LOGI(TAG, "Initializing Touch Driver...");

  esp_lcd_panel_io_i2c_config_t tp_io_config = {};
  memset(&tp_io_config, 0, sizeof(esp_lcd_panel_io_i2c_config_t));

  // 1. Use the dynamically passed I2C address
  tp_io_config.dev_addr = config::Touch::I2C_ADDRESS;
  tp_io_config.scl_speed_hz = config::I2CConfig::CLK_SPEED;
  tp_io_config.control_phase_bytes = 1;
  tp_io_config.dc_bit_offset = 0;
  tp_io_config.lcd_cmd_bits = 8;
  tp_io_config.flags.disable_control_phase = 1;

  if (esp_err_t err = esp_lcd_new_panel_io_i2c(I2CMaster::instance().get_bus_handle(),
                                               &tp_io_config, &io_handle_)) {
    return EspError(err).log(TAG, "Failed to create touch I2C IO");
  }

  esp_lcd_touch_config_t tp_config = {
      .x_max = Config::MAX_X,
      .y_max = Config::MAX_Y,
      .rst_gpio_num = config::Touch::PIN_RESET,
      // Managed directly via GpioIsr below to avoid esp_lcd_touch calling
      // gpio_install_isr_service(0) unconditionally (which spams ESP_LOGE when already installed)
      // and wiping out the pin's pull-up configuration.
      .int_gpio_num = GPIO_NUM_NC,
      .levels = {.reset = 0, .interrupt = 0},
      .flags =
          {
              .swap_xy = Config::SWAP_XY,
              .mirror_x = Config::MIRROR_X,
              .mirror_y = Config::MIRROR_Y,
          },
      .process_coordinates = nullptr,
      .interrupt_callback = nullptr,
      .user_data = this,
      .driver_data = nullptr,
  };

  esp_err_t err = driver_init_fn(io_handle_, &tp_config, &touch_handle_);
  // CST816S enters auto-sleep ~1-2s after reset and stops ACKing I2C until reset again.
  if (err != ESP_OK && reset_touch_via_exio()) {
    ESP_LOGW(TAG, "Touch init failed (%s); retried after EXIO touch reset", esp_err_to_name(err));
    err = driver_init_fn(io_handle_, &tp_config, &touch_handle_);
  }
  if (err != ESP_OK) {
    reset();  // 3. Rollback the io_handle_ allocation
    return EspError(err).log(TAG, "Failed to execute touch driver init function");
  }

  lv_indev_ = lv_indev_create();
  if (!lv_indev_) {
    reset();  // 3. Rollback both IO and Touch handles
    return EspError(ESP_ERR_NO_MEM).log(TAG, "Failed to create LVGL input device");
  }

  lv_indev_set_type(lv_indev_, LV_INDEV_TYPE_POINTER);
  lv_indev_set_read_cb(lv_indev_, lvgl_read_cb);
  lv_indev_set_user_data(lv_indev_, this);
  lv_indev_set_mode(lv_indev_, LV_INDEV_MODE_EVENT);

  if constexpr (config::Touch::PIN_INTERRUPT != GPIO_NUM_NC) {
    irq_.emplace(config::Touch::PIN_INTERRUPT);
    if (EspError err = irq_->attach({.intr = GPIO_INTR_NEGEDGE, .pull = GPIO_PULLUP_ONLY},
                                    &Touch::on_irq, this)) {
      reset();
      return err.log(TAG, "Failed to attach touch interrupt");
    }
  }

  cpu_lock_.enable(true, "touch_cpu");
  ESP_LOGI(TAG, "Touch initialization complete.");
  return ESP_OK;
}

EspResult<> Touch::reset() {
  irq_.reset();  // Detach interrupt first so the ISR cannot fire during teardown.
  cpu_lock_.enable(false);
  esp_err_t final_err = ESP_OK;
  if (lv_indev_) {
    lv_indev_delete(lv_indev_);
    lv_indev_ = nullptr;
  }
  if (touch_handle_) {
    esp_err_t err = esp_lcd_touch_del(touch_handle_);
    if (final_err == ESP_OK) final_err = err;
    touch_handle_ = nullptr;
  }
  if (io_handle_) {
    esp_err_t err = esp_lcd_panel_io_del(io_handle_);
    if (final_err == ESP_OK) final_err = err;
    io_handle_ = nullptr;
  }
  return final_err;
}

void Touch::set_enabled(bool enabled) {
  halpp::Display::Guard lock;
  is_enabled_ = enabled;
  if (!lv_indev_) return;

  lv_indev_enable(lv_indev_, enabled);
  if (!enabled) {
    // Pause the event-mode read timer in case sleep was triggered mid-touch so LVGL
    // doesn't keep waking the CPU every LV_DEF_REFR_PERIOD while asleep.
    if (lv_timer_t* timer = lv_indev_get_read_timer(lv_indev_)) {
      lv_timer_pause(timer);
    }
    lv_indev_reset(lv_indev_, nullptr);
    is_touching_ = false;
    irq_fired_ = false;
    ignore_until_release_ = false;
  }
}

void Touch::maybe_indev_read() {
  task_pending_.store(false, std::memory_order_release);
  if (!lv_indev_ || (!irq_fired_ && !is_touching_)) return;

  ScopedPmLock cpu_boost(cpu_lock_);
  halpp::Display::Guard lock;
  if (!is_enabled_) {
    // First touch while asleep: wake the screen and ignore this press until the finger is
    // released so waking up never triggers a phantom click.
    ignore_until_release_ = true;
    if (on_screen_touched) on_screen_touched();
    if (!is_enabled_) {
      // Touch stayed disabled; discard the IRQ without touching I2C.
      irq_fired_ = false;
      return;
    }
    // Touch is now re-enabled: read once to consume the IRQ and check whether the finger
    // is still down (keeping ignore_until_release_ armed) or already lifted.
    lv_indev_read(lv_indev_);
    return;
  }

  lv_indev_read(lv_indev_);
  if (on_screen_touched) on_screen_touched();
}

void Touch::lvgl_read_cb(lv_indev_t* indev, lv_indev_data_t* data) {
  Touch* touch = static_cast<Touch*>(lv_indev_get_user_data(indev));

  // 1. THE STICKY GATE
  if (touch->irq_fired_ || touch->is_touching_) {
    esp_err_t read_err = esp_lcd_touch_read_data(touch->touch_handle_);
    touch->irq_fired_ = false;
    if (read_err != ESP_OK) {
      ++touch->consecutive_i2c_errors_;
      ESP_LOGW(TAG, "Touch I2C read failed: %s (consecutive=%u)", esp_err_to_name(read_err),
               static_cast<unsigned>(touch->consecutive_i2c_errors_));
      // Release any stuck press state and reset the I2C bus if errors persist.
      touch->is_touching_ = false;
      data->state = LV_INDEV_STATE_RELEASED;
      if (touch->consecutive_i2c_errors_ >= 3) {
        ESP_LOGW(TAG, "Resetting I2C master bus after consecutive touch read errors");
        esp_err_t reset_err = I2CMaster::instance().reset();
        if (reset_err != ESP_OK) {
          ESP_LOGE(TAG, "I2C bus reset failed: %s", esp_err_to_name(reset_err));
        }
        touch->consecutive_i2c_errors_ = 0;
      }
      return;
    }
    if (touch->consecutive_i2c_errors_ > 0) {
      ESP_LOGI(TAG, "Touch I2C recovered after %u error(s)",
               static_cast<unsigned>(touch->consecutive_i2c_errors_));
      touch->consecutive_i2c_errors_ = 0;
    }
  }

  // 2. Read the driver's cache
  esp_lcd_touch_point_data_t touch_data[1];
  uint8_t cnt = 0;
  esp_err_t err = esp_lcd_touch_get_data(touch->touch_handle_, touch_data, &cnt, 1);
  const bool is_currently_touching = (err == ESP_OK && cnt > 0);

  // Keep the I2C gate open for the next LVGL tick if touching
  touch->is_touching_ = is_currently_touching;

  // 3. Ghost Click Protection after waking from sleep
  if (is_currently_touching && touch->ignore_until_release_) {
    data->state = LV_INDEV_STATE_RELEASED;
    return;
  }
  touch->ignore_until_release_ = false;

  // 4. Pass data to LVGL
  if (is_currently_touching) {
    data->point.x = touch_data[0].x;
    data->point.y = touch_data[0].y;
    data->state = LV_INDEV_STATE_PRESSED;
  } else {
    data->state = LV_INDEV_STATE_RELEASED;
  }
}

IRAM_ATTR void Touch::on_irq(void* arg) {
  auto* self = static_cast<Touch*>(arg);
  // 1. Set the internal flag to open the LVGL read gate
  self->irq_fired_ = true;
  if constexpr (config::lvgl::USE_MAIN_LOOP) {
    if (self->task_pending_.exchange(true, std::memory_order_acq_rel)) return;  // Already scheduled
    main_loop.push<&Touch::maybe_indev_read>(self);
  } else {
    if (self->on_screen_touched) self->on_screen_touched();
  }
}
}  // namespace halpp::display

#else
#pragma message("Install espressif/esp_lcd_touch to use Touch module")
#endif