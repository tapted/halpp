#include "halpp/gpio/bidi_switch_knob.hpp"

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

  const int64_t now = esp_timer_get_time();
  const int64_t armed_baseline = now - static_cast<int64_t>(config_.debounce_us);

  auto init_channel = [&](ChannelState& ch, gpio_num_t pin) {
    ch.pin = pin;
    const bool active = (gpio_get_level(pin) != 0) != config_.active_low;
    // If a contact is resting closed at init, seed timestamps to `now` so release bounce is
    // ignored; if open, pre-arm so the very first detent is accepted immediately.
    ch.last_press_us = active ? now : armed_baseline;
    ch.last_release_us = active ? now : armed_baseline;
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
  pending_delta_.store(0, std::memory_order_relaxed);
  dispatch_pending_.store(false, std::memory_order_relaxed);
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

  if (!active) {
    // Unconditionally record release time so subsequent break-bounce falling edges within
    // debounce_us are rejected, even after a very short fast-spin pulse.
    ch.last_release_us = now;
    return;
  }

  const int64_t debounce = static_cast<int64_t>(config_.debounce_us);
  if ((now - ch.last_release_us < debounce) || (now - ch.last_press_us < debounce)) {
    return;
  }

  ch.last_press_us = now;
  count_.fetch_add(step, std::memory_order_relaxed);
  pending_delta_.fetch_add(step, std::memory_order_acq_rel);

  if (config_.loop != nullptr && has_callback_.load(std::memory_order_acquire)) {
    if (!dispatch_pending_.exchange(true, std::memory_order_acq_rel)) {
      config_.loop->push_func_from_isr(&BidiSwitchKnob::dispatch_callback, this);
    }
  }
}

void BidiSwitchKnob::dispatch_callback(void* arg) {
  auto* self = static_cast<BidiSwitchKnob*>(arg);
  // Clear dispatch_pending_ BEFORE draining pending_delta_ so an ISR firing concurrently
  // cannot leave a delta undelivered.
  self->dispatch_pending_.store(false, std::memory_order_release);
  const int32_t delta = self->pending_delta_.exchange(0, std::memory_order_acq_rel);
  if (delta == 0) return;

  if (self->on_rotate_) {
    self->on_rotate_(delta, self->ctx_);
  }
}

}  // namespace halpp::gpio
