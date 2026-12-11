#include "debounced_input.hpp"

#include <algorithm>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/timers.h>

static constexpr char TAG[] = "DebouncedInput";

namespace halpp::gpio {

EspResult<> DebouncedInput::begin(Config config) {
  if (isr_.attached()) return ESP_OK;

  on_changed_ = config.on_changed;
  ctx_ = config.ctx;

  // 1. Configure the GPIO hardware (interrupts stay disabled until the timer is ready)
  if (EspError err = isr_.configure({.pull = config.pull_mode})) {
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

  // 3. Attach the ISR handler and arm the interrupt trigger.
  if (EspError err = isr_.attach(config.intr_type, &DebouncedInput::on_isr, this)) {
    xTimerDelete(debounce_timer_, portMAX_DELAY);
    debounce_timer_ = nullptr;
    return err.log(TAG, "Failed to add ISR handler for GPIO");
  }
  return ESP_OK;
}

DebouncedInput::~DebouncedInput() {
  // Graceful teardown in reverse order of construction
  isr_.detach();

  if (debounce_timer_) {
    // Block up to portMAX_DELAY to ensure the timer is fully deleted from FreeRTOS memory
    xTimerDelete(debounce_timer_, portMAX_DELAY);
    debounce_timer_ = nullptr;
  }
}

void IRAM_ATTR DebouncedInput::on_isr(void* arg) {
  auto* self = static_cast<DebouncedInput*>(arg);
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