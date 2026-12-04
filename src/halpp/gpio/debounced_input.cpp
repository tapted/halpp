#include "debounced_input.hpp"

#include <algorithm>
#include <driver/gpio.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/timers.h>

static constexpr char TAG[] = "DebouncedInput";

namespace halpp::gpio {

EspResult<> DebouncedInput::begin(Config config) {
  if (isr_installed_) return ESP_OK;

  on_changed_ = config.on_changed;
  ctx_ = config.ctx;

  // 1. Configure the GPIO hardware
  gpio_config_t io_conf = {};
  io_conf.pin_bit_mask = (1ULL << pin_);
  io_conf.mode = GPIO_MODE_INPUT;
  io_conf.pull_up_en =
      (config.pull_mode == GPIO_PULLUP_ONLY || config.pull_mode == GPIO_PULLUP_PULLDOWN)
          ? GPIO_PULLUP_ENABLE
          : GPIO_PULLUP_DISABLE;
  io_conf.pull_down_en =
      (config.pull_mode == GPIO_PULLDOWN_ONLY || config.pull_mode == GPIO_PULLUP_PULLDOWN)
          ? GPIO_PULLDOWN_ENABLE
          : GPIO_PULLDOWN_DISABLE;
  io_conf.intr_type = config.intr_type;
  if (EspError err = gpio_config(&io_conf)) {
    return err.log(TAG, "Failed to configure GPIO");
  }

  // Seed initial baseline before enabling the ISR to avoid a race with the first edge.
  last_stable_state_ = get_level();

  // 2. Create the FreeRTOS Timer (period must be >= 1 tick)
  TickType_t debounce_ticks = std::max<TickType_t>(1, pdMS_TO_TICKS(config.debounce_ms));
  debounce_timer_ = xTimerCreate("debounce_tmr", debounce_ticks,
                                 pdFALSE,  // One-shot mode
                                 this,     // Bind instance to Timer ID
                                 timer_callback);
  if (!debounce_timer_) {
    return EspError(ESP_ERR_NO_MEM).log(TAG, "Failed to create debounce timer");
  }

  // 3. Attach the pin to our static handler, installing the ISR service only if not yet installed.
  esp_err_t err = gpio_isr_handler_add(pin_, isr_handler, this);
  if (err == ESP_ERR_INVALID_STATE) {
    err = gpio_install_isr_service(0);
    if (err == ESP_OK || err == ESP_ERR_INVALID_STATE) {
      err = gpio_isr_handler_add(pin_, isr_handler, this);
    }
  }
  if (EspError isr_err = err) {
    xTimerDelete(debounce_timer_, portMAX_DELAY);
    debounce_timer_ = nullptr;
    return isr_err.log(TAG, "Failed to add ISR handler for GPIO");
  }
  isr_installed_ = true;
  return ESP_OK;
}

DebouncedInput::~DebouncedInput() {
  // Graceful teardown in reverse order of construction
  if (isr_installed_) {
    gpio_isr_handler_remove(pin_);
    isr_installed_ = false;
  }

  if (debounce_timer_) {
    // Block up to portMAX_DELAY to ensure the timer is fully deleted from FreeRTOS memory
    xTimerDelete(debounce_timer_, portMAX_DELAY);
    debounce_timer_ = nullptr;
  }
}

bool DebouncedInput::get_level() const {
  return gpio_get_level(pin_) == 1;
}

void IRAM_ATTR DebouncedInput::isr_handler(void* arg) {
  // Hardware Context: Cast the arg back to our object instance
  DebouncedInput* self = static_cast<DebouncedInput*>(arg);

  if (!self->debounce_timer_) return;

  BaseType_t higher_priority_task_woken = pdFALSE;
  xTimerResetFromISR(self->debounce_timer_, &higher_priority_task_woken);

  if (higher_priority_task_woken) {
    portYIELD_FROM_ISR();
  }
}

void DebouncedInput::timer_callback(TimerHandle_t xTimer) {
  // Software Context: Extract our object instance from the Timer ID
  DebouncedInput* self = static_cast<DebouncedInput*>(pvTimerGetTimerID(xTimer));
  if (!self) return;

  bool current_state = self->get_level();
  if (current_state != self->last_stable_state_) {
    self->last_stable_state_ = current_state;

    if (self->on_changed_) {
      self->on_changed_(current_state, self->ctx_);
    }
  }
}

}  // namespace halpp::gpio