#pragma once

#include <atomic>
#include <cstdint>
#include <limits>
#include <optional>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <hal/gpio_types.h>
#include <soc/gpio_num.h>

#include "espbase/esp_result.hpp"
#include "espbase/gpio.hpp"
#include "espbase/main_loop.hpp"
#include "halpp/config.hpp"
#include "halpp/core/default_instance.hpp"

namespace halpp::gpio {

/**
 * @brief Interrupt-driven driver for bidirectional rotary pulse switches (e.g. Alps Alpine
 * SSCM110100).
 *
 * Unlike quadrature (Gray-code) encoders, a bidirectional pulse switch has two independent
 * momentary contacts: rotating clockwise pulses PIN_A and rotating counter-clockwise pulses PIN_B.
 *
 * Per channel:
 *  - A `GPIO_INTR_ANYEDGE` ISR tracks the contact level. An inactive->active edge (re)starts a
 *    one-shot `esp_timer` for `debounce_us` directly from the ISR; an active->inactive edge
 *    cancels it, so make/break chatter keeps restarting the confirmation window.
 *  - When the timer fires and the contact is still active, the detent is counted (latency is
 *    `debounce_us` after the last make edge). If the timer task is late and the contact has
 *    already released after being held >= `debounce_us`, the release edge counts it instead.
 *  - Snap-back guard: a pulse on one contact that begins within `reverse_lockout_us` of a counted
 *    detent releasing on the opposite contact (or while it is still held) is rejected.
 *
 * Zero idle polling. Callbacks are coalesced and dispatched on `config.loop` in task context.
 */
class BidiSwitchKnob : public DefaultInstance<BidiSwitchKnob> {
 public:
  // Invoked on `config.loop` (default: `main_loop`) in task context with the coalesced detent
  // delta since the previous callback (+N for CW / PIN_A, -N for CCW / PIN_B).
  using Callback = void (*)(int32_t delta, void* ctx);

  struct Config {
    gpio_num_t pin_a = halpp::config::Knob::PIN_A;  // CW / right pulse (+1)
    gpio_num_t pin_b = halpp::config::Knob::PIN_B;  // CCW / left pulse (-1)
    bool active_low = halpp::config::Knob::ACTIVE_LOW;
    gpio_pull_mode_t pull_mode = halpp::config::Knob::PULL_MODE;
    uint32_t debounce_us = halpp::config::Knob::DEBOUNCE_US;
    uint32_t reverse_lockout_us = halpp::config::Knob::REVERSE_LOCKOUT_US;  // 0 disables
    Callback on_rotate = nullptr;
    void* ctx = nullptr;
    // Loop used for callback dispatch. nullptr disables callbacks entirely (poll take_delta()
    // instead); debouncing is unaffected.
    MainLoopBase* loop = &main_loop;
  };

  constexpr BidiSwitchKnob() = default;
  explicit constexpr BidiSwitchKnob(Config config)
      : config_(config),
        on_rotate_(config.on_rotate),
        ctx_(config.ctx),
        has_callback_(config.on_rotate != nullptr) {}
  // Note: must not be destroyed while a dispatch is still queued on `config.loop` (the default
  // instance lives for the program lifetime).
  ~BidiSwitchKnob();

  BidiSwitchKnob(const BidiSwitchKnob&) = delete;
  BidiSwitchKnob& operator=(const BidiSwitchKnob&) = delete;
  BidiSwitchKnob(BidiSwitchKnob&&) = delete;
  BidiSwitchKnob& operator=(BidiSwitchKnob&&) = delete;

  EspResult<> init();
  EspResult<> reset();
  bool is_initialized() const { return isr_a_.has_value() && isr_b_.has_value(); }

  // Cumulative detent count (+CW, -CCW). Safe to call from any task or ISR.
  int32_t count() const { return count_.load(std::memory_order_relaxed); }

  // Resets the cumulative detent count (does not clear pending_delta_).
  void reset_count(int32_t value = 0) { count_.store(value, std::memory_order_relaxed); }

  // Atomically reads and clears the accumulated detent delta since the last call (or callback).
  // Use for polling (e.g. from an LVGL indev read callback) when no callback is registered.
  int32_t take_delta() { return pending_delta_.exchange(0, std::memory_order_acq_rel); }

  // Replaces (or clears with nullptr) the rotation callback at runtime without reinitializing
  // GPIO ISRs. Must be called from `config.loop` (main_loop) or before init(). Discards any
  // unconsumed delta from a previous subscriber so new screens start clean.
  void set_callback(Callback cb, void* ctx = nullptr);

  const Config& config() const { return config_; }

 private:
  struct Channel {
    gpio_num_t pin = GPIO_NUM_NC;
    int32_t step = 0;
    esp_timer_handle_t timer = nullptr;
    int64_t active_since_us = 0;
    // Release time of the last *counted* detent (for the opposite channel's lockout).
    int64_t counted_release_us = std::numeric_limits<int64_t>::min() / 2;
    bool active = false;    // Last level observed by the ISR.
    bool resolved = false;  // Current activation already accepted or rejected.
    bool counted = false;   // Current activation was accepted.
  };

  static void on_isr_a(void* arg);
  static void on_isr_b(void* arg);
  static void on_timer_a(void* arg);
  static void on_timer_b(void* arg);
  static void dispatch_callback(void* arg);

  void handle_edge(Channel& ch, const Channel& other);
  void confirm(Channel& ch, const Channel& other);
  bool resolve_locked(Channel& ch, const Channel& other);
  void publish(int32_t step);

  const Config config_{};
  Callback on_rotate_ = nullptr;
  void* ctx_ = nullptr;
  std::atomic<bool> has_callback_{false};

  portMUX_TYPE state_mux_ = portMUX_INITIALIZER_UNLOCKED;
  Channel ch_a_{};
  Channel ch_b_{};

  std::atomic<int32_t> count_{0};
  std::atomic<int32_t> pending_delta_{0};
  std::atomic<bool> dispatch_pending_{false};

  // Declared last so ISR handlers are always detached before state is torn down.
  std::optional<GpioIsr> isr_a_;
  std::optional<GpioIsr> isr_b_;
};

}  // namespace halpp::gpio
