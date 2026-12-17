#include "halpp/gpio/bidi_switch_knob.hpp"

#include <algorithm>
#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_log.h>
#include <esp_timer.h>

namespace halpp::gpio {

namespace {
constexpr char TAG[] = "BidiSwitchKnob";
}  // namespace

BidiSwitchKnob::~BidiSwitchKnob() {
  reset();
}

EspResult<> BidiSwitchKnob::init() {
  if (is_initialized()) return ESP_OK;

  if (config_.pin_a == GPIO_NUM_NC || config_.pin_b == GPIO_NUM_NC) {
    return EspError(ESP_ERR_INVALID_ARG).log(TAG, "PIN_A and PIN_B must be configured");
  }

  pending_delta_.store(0, std::memory_order_relaxed);
  dispatch_pending_.store(false, std::memory_order_relaxed);
  timer_arm_pending_.store(false, std::memory_order_relaxed);

  if (config_.loop != nullptr) {
    esp_timer_create_args_t timer_args = {
        .callback = &BidiSwitchKnob::on_confirm_timer,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "knob_confirm",
        .skip_unhandled_events = true,
    };
    if (EspError err = esp_timer_create(&timer_args, &confirm_timer_)) {
      return err.log(TAG, "Failed to create confirm timer");
    }
  }

  isr_a_.emplace(config_.pin_a);
  isr_b_.emplace(config_.pin_b);

  if (EspError err = isr_a_->configure({.pull = config_.pull_mode})) {
    reset();
    return err.log(TAG, "Failed to configure PIN_A");
  }
  if (EspError err = isr_b_->configure({.pull = config_.pull_mode})) {
    reset();
    return err.log(TAG, "Failed to configure PIN_B");
  }

  auto init_channel = [&](ChannelState& ch, gpio_num_t pin) {
    ch.pin = pin;
    ch.active_since_us = 0;
    // Leave is_active = false even if resting closed at boot so releasing it doesn't fire a
    // phantom detent.
    ch.is_active = false;
    ch.counted = false;
  };
  init_channel(ch_a_, config_.pin_a);
  init_channel(ch_b_, config_.pin_b);

  if (EspError err = isr_a_->attach(GPIO_INTR_ANYEDGE, &BidiSwitchKnob::on_isr_a, this)) {
    reset();
    return err.log(TAG, "Failed to attach ISR for PIN_A");
  }
  if (EspError err = isr_b_->attach(GPIO_INTR_ANYEDGE, &BidiSwitchKnob::on_isr_b, this)) {
    reset();
    return err.log(TAG, "Failed to attach ISR for PIN_B");
  }

  ESP_LOGI(TAG, "Initialized (PIN_A=%d, PIN_B=%d, active_low=%d, debounce=%lu us)",
           static_cast<int>(config_.pin_a), static_cast<int>(config_.pin_b),
           config_.active_low ? 1 : 0, static_cast<unsigned long>(config_.debounce_us));
  return ESP_OK;
}

EspResult<> BidiSwitchKnob::reset() {
  isr_a_.reset();
  isr_b_.reset();
  if (confirm_timer_) {
    esp_timer_stop(confirm_timer_);
    esp_timer_delete(confirm_timer_);
    confirm_timer_ = nullptr;
  }
  pending_delta_.store(0, std::memory_order_relaxed);
  dispatch_pending_.store(false, std::memory_order_relaxed);
  timer_arm_pending_.store(false, std::memory_order_relaxed);
  return ESP_OK;
}

void BidiSwitchKnob::set_callback(Callback cb, void* ctx) {
  has_callback_.store(false, std::memory_order_release);
  on_rotate_ = cb;
  ctx_ = ctx;
  pending_delta_.store(0, std::memory_order_relaxed);
  has_callback_.store(cb != nullptr, std::memory_order_release);
}

void IRAM_ATTR BidiSwitchKnob::on_isr_a(void* arg) {
  auto* self = static_cast<BidiSwitchKnob*>(arg);
  self->handle_edge(self->ch_a_, +1);
}

void IRAM_ATTR BidiSwitchKnob::on_isr_b(void* arg) {
  auto* self = static_cast<BidiSwitchKnob*>(arg);
  self->handle_edge(self->ch_b_, -1);
}

void IRAM_ATTR BidiSwitchKnob::handle_edge(ChannelState& ch, int32_t step) {
  const int64_t now = esp_timer_get_time();
  const bool active = (gpio_get_level(ch.pin) != 0) != config_.active_low;

  int8_t accepted = 0;
  bool arm_timer = false;

  portENTER_CRITICAL_ISR(&state_mux_);
  if (active) {
    if (!ch.is_active) {
      ch.is_active = true;
      ch.counted = false;
      ch.active_since_us = now;
      arm_timer = true;
    }
  } else {
    if (ch.is_active) {
      ch.is_active = false;
      // Fast-spin fallback: if the contact released after >= debounce_us before the one-shot
      // confirm timer fired, count it immediately on release.
      if (!ch.counted && (now - ch.active_since_us) >= static_cast<int64_t>(config_.debounce_us)) {
        ch.counted = true;
        accepted = static_cast<int8_t>(step);
      }
    }
  }
  portEXIT_CRITICAL_ISR(&state_mux_);

  if (accepted != 0) {
    count_.fetch_add(accepted, std::memory_order_relaxed);
    pending_delta_.fetch_add(accepted, std::memory_order_acq_rel);
  }

  bool need_dispatch = (accepted != 0 && has_callback_.load(std::memory_order_acquire));
  if (arm_timer && confirm_timer_ != nullptr) {
    timer_arm_pending_.store(true, std::memory_order_release);
    need_dispatch = true;
  }

  if (need_dispatch && config_.loop != nullptr) {
    if (!dispatch_pending_.exchange(true, std::memory_order_acq_rel)) {
      config_.loop->push_func_from_isr(&BidiSwitchKnob::dispatch_callback, this);
    }
  }
}

void BidiSwitchKnob::check_and_arm_confirm_timer() {
  const int64_t now = esp_timer_get_time();
  const int64_t debounce = static_cast<int64_t>(config_.debounce_us);

  int32_t confirmed_delta = 0;
  int64_t next_delay_us = 0;

  auto evaluate = [&](ChannelState& ch, int32_t step) {
    if (!ch.is_active || ch.counted) return;
    const bool still_active = (gpio_get_level(ch.pin) != 0) != config_.active_low;
    if (!still_active) {
      ch.is_active = false;
      return;
    }
    const int64_t elapsed = now - ch.active_since_us;
    if (elapsed >= debounce) {
      ch.counted = true;
      confirmed_delta += step;
    } else {
      const int64_t rem = debounce - elapsed;
      next_delay_us = (next_delay_us == 0) ? rem : std::min(next_delay_us, rem);
    }
  };

  portENTER_CRITICAL(&state_mux_);
  evaluate(ch_a_, +1);
  evaluate(ch_b_, -1);
  portEXIT_CRITICAL(&state_mux_);

  if (confirm_timer_) {
    esp_timer_stop(confirm_timer_);
    if (next_delay_us > 0) {
      esp_timer_start_once(confirm_timer_, static_cast<uint64_t>(next_delay_us));
    }
  }

  if (confirmed_delta != 0) {
    count_.fetch_add(confirmed_delta, std::memory_order_relaxed);
    pending_delta_.fetch_add(confirmed_delta, std::memory_order_acq_rel);
    if (config_.loop != nullptr && has_callback_.load(std::memory_order_acquire)) {
      if (!dispatch_pending_.exchange(true, std::memory_order_acq_rel)) {
        config_.loop->push_func(&BidiSwitchKnob::dispatch_callback, this);
      }
    }
  }
}

void BidiSwitchKnob::on_confirm_timer(void* arg) {
  auto* self = static_cast<BidiSwitchKnob*>(arg);
  self->check_and_arm_confirm_timer();
}

void BidiSwitchKnob::dispatch_callback(void* arg) {
  auto* self = static_cast<BidiSwitchKnob*>(arg);
  // Clear dispatch_pending_ BEFORE draining so an ISR firing concurrently cannot be lost.
  self->dispatch_pending_.store(false, std::memory_order_release);
  if (self->timer_arm_pending_.exchange(false, std::memory_order_acq_rel)) {
    self->check_and_arm_confirm_timer();
  }
  const int32_t delta = self->pending_delta_.exchange(0, std::memory_order_acq_rel);
  if (delta == 0) return;

  if (self->on_rotate_) {
    self->on_rotate_(delta, self->ctx_);
  }
}

}  // namespace halpp::gpio
