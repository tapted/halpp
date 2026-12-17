#include "halpp/gpio/bidi_switch_knob.hpp"

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <hal/gpio_ll.h>

namespace halpp::gpio {

namespace {
constexpr char TAG[] = "BidiSwitchKnob";

// Register-level read: inlined into the ISR (driver `gpio_get_level` lives in flash unless
// CONFIG_GPIO_CTRL_FUNC_IN_IRAM is set).
[[gnu::always_inline]] inline bool level_active(gpio_num_t pin, bool active_low) {
  return (gpio_ll_get_level(&GPIO, static_cast<uint32_t>(pin)) != 0) != active_low;
}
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

  // Leave `active = false` even if a contact rests closed at boot: its first edge is then a
  // release matching the stored level, so it can never produce a phantom detent.
  ch_a_ = {.pin = config_.pin_a, .step = +1};
  ch_b_ = {.pin = config_.pin_b, .step = -1};

  auto create_timer = [](esp_timer_cb_t cb, void* arg, const char* name,
                         esp_timer_handle_t* out) -> EspResult<> {
    const esp_timer_create_args_t args = {
        .callback = cb,
        .arg = arg,
        .dispatch_method = ESP_TIMER_TASK,
        .name = name,
        .skip_unhandled_events = false,
    };
    return esp_timer_create(&args, out);
  };
  if (EspError err = create_timer(&on_timer_a, this, "knob_a", &ch_a_.timer)) {
    reset();
    return err.log(TAG, "Failed to create PIN_A confirm timer");
  }
  if (EspError err = create_timer(&on_timer_b, this, "knob_b", &ch_b_.timer)) {
    reset();
    return err.log(TAG, "Failed to create PIN_B confirm timer");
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
  if (EspError err = isr_a_->attach(GPIO_INTR_ANYEDGE, &BidiSwitchKnob::on_isr_a, this)) {
    reset();
    return err.log(TAG, "Failed to attach ISR for PIN_A");
  }
  if (EspError err = isr_b_->attach(GPIO_INTR_ANYEDGE, &BidiSwitchKnob::on_isr_b, this)) {
    reset();
    return err.log(TAG, "Failed to attach ISR for PIN_B");
  }

  ESP_LOGI(TAG, "Initialized (PIN_A=%d, PIN_B=%d, active_low=%d, debounce=%lu us, lockout=%lu us)",
           static_cast<int>(config_.pin_a), static_cast<int>(config_.pin_b),
           config_.active_low ? 1 : 0, static_cast<unsigned long>(config_.debounce_us),
           static_cast<unsigned long>(config_.reverse_lockout_us));
  return ESP_OK;
}

EspResult<> BidiSwitchKnob::reset() {
  // Detach ISRs first so nothing re-arms the timers while they are being torn down.
  isr_a_.reset();
  isr_b_.reset();
  for (Channel* ch : {&ch_a_, &ch_b_}) {
    if (ch->timer != nullptr) {
      esp_timer_stop_blocking(ch->timer, portMAX_DELAY);  // Waits out an in-flight confirm().
      esp_timer_delete(ch->timer);
    }
    *ch = Channel{};
  }
  pending_delta_.store(0, std::memory_order_relaxed);
  dispatch_pending_.store(false, std::memory_order_relaxed);
  return ESP_OK;
}

void BidiSwitchKnob::set_callback(Callback cb, void* ctx) {
  // Same thread as dispatch_callback(), so on_rotate_/ctx_ need no extra synchronization;
  // has_callback_ only gates whether ISR/timer contexts bother queueing a dispatch.
  on_rotate_ = cb;
  ctx_ = ctx;
  pending_delta_.store(0, std::memory_order_relaxed);
  has_callback_.store(cb != nullptr, std::memory_order_release);
}

void IRAM_ATTR BidiSwitchKnob::on_isr_a(void* arg) {
  auto* self = static_cast<BidiSwitchKnob*>(arg);
  self->handle_edge(self->ch_a_, self->ch_b_);
}

void IRAM_ATTR BidiSwitchKnob::on_isr_b(void* arg) {
  auto* self = static_cast<BidiSwitchKnob*>(arg);
  self->handle_edge(self->ch_b_, self->ch_a_);
}

void BidiSwitchKnob::on_timer_a(void* arg) {
  auto* self = static_cast<BidiSwitchKnob*>(arg);
  self->confirm(self->ch_a_, self->ch_b_);
}

void BidiSwitchKnob::on_timer_b(void* arg) {
  auto* self = static_cast<BidiSwitchKnob*>(arg);
  self->confirm(self->ch_b_, self->ch_a_);
}

// ISR context. Edge interrupt status is cleared before this runs, so an edge landing after the
// level read re-triggers the ISR and `ch.active` always converges to the real pin level.
void IRAM_ATTR BidiSwitchKnob::handle_edge(Channel& ch, const Channel& other) {
  const int64_t now = esp_timer_get_time();
  const bool active = level_active(ch.pin, config_.active_low);

  bool start_timer = false;
  bool stop_timer = false;
  bool accepted = false;

  portENTER_CRITICAL_ISR(&state_mux_);
  if (active != ch.active) {
    ch.active = active;
    if (active) {
      // Make (or chatter re-make): restart the confirmation window.
      ch.active_since_us = now;
      ch.resolved = false;
      ch.counted = false;
      start_timer = true;
    } else {
      // Break: cancel any pending confirm. If the contact was already held for the full window
      // but the timer task hasn't run yet, resolve it here instead of dropping it.
      stop_timer = true;
      if (!ch.resolved && now - ch.active_since_us >= static_cast<int64_t>(config_.debounce_us)) {
        accepted = resolve_locked(ch, other);
      }
      if (ch.counted) ch.counted_release_us = now;
    }
  }
  portEXIT_CRITICAL_ISR(&state_mux_);

  // Each channel's timer is only started/stopped from its own (non-reentrant) ISR, so these
  // calls need no extra locking. A stale callback that slips past stop() is filtered in confirm().
  if (start_timer) {
    esp_timer_stop(ch.timer);
    esp_timer_start_once(ch.timer, config_.debounce_us);
  } else if (stop_timer) {
    esp_timer_stop(ch.timer);
  }

  if (accepted) publish(ch.step);
}

// esp_timer task context: fires `debounce_us` after the most recent make edge.
void BidiSwitchKnob::confirm(Channel& ch, const Channel& other) {
  const int64_t now = esp_timer_get_time();
  bool accepted = false;

  portENTER_CRITICAL(&state_mux_);
  if (ch.active && !ch.resolved &&
      now - ch.active_since_us >= static_cast<int64_t>(config_.debounce_us)) {
    accepted = resolve_locked(ch, other);
  }
  portEXIT_CRITICAL(&state_mux_);

  if (accepted) publish(ch.step);
}

// Caller holds state_mux_. Decides (once per activation) whether a debounced pulse is a real
// detent or a snap-back ghost from the opposite contact.
bool IRAM_ATTR BidiSwitchKnob::resolve_locked(Channel& ch, const Channel& other) {
  ch.resolved = true;
  const auto lockout = static_cast<int64_t>(config_.reverse_lockout_us);
  if (lockout > 0) {
    if (other.active && other.counted) return false;
    if (ch.active_since_us - other.counted_release_us < lockout) return false;
  }
  ch.counted = true;
  return true;
}

// ISR or esp_timer task context.
void IRAM_ATTR BidiSwitchKnob::publish(int32_t step) {
  count_.fetch_add(step, std::memory_order_relaxed);
  pending_delta_.fetch_add(step, std::memory_order_acq_rel);

  if (config_.loop == nullptr || !has_callback_.load(std::memory_order_acquire)) return;
  if (dispatch_pending_.exchange(true, std::memory_order_acq_rel)) return;
  if (!config_.loop->push_func(&BidiSwitchKnob::dispatch_callback, this)) {
    // Queue full: don't leave the flag stuck, or no callback would ever be queued again.
    // The delta stays in pending_delta_ and is delivered with the next detent.
    dispatch_pending_.store(false, std::memory_order_release);
  }
}

// `config.loop` task context.
void BidiSwitchKnob::dispatch_callback(void* arg) {
  auto* self = static_cast<BidiSwitchKnob*>(arg);
  // Clear BEFORE draining so a detent published concurrently queues a fresh dispatch.
  self->dispatch_pending_.store(false, std::memory_order_release);
  // Callback cleared since this was queued: leave the delta for take_delta().
  if (self->on_rotate_ == nullptr) return;
  const int32_t delta = self->pending_delta_.exchange(0, std::memory_order_acq_rel);
  if (delta != 0) self->on_rotate_(delta, self->ctx_);
}

}  // namespace halpp::gpio
