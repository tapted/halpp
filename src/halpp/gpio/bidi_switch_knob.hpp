#pragma once

#include <atomic>
#include <cstdint>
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
 * Debouncing uses GPIO interrupts (`GPIO_INTR_ANYEDGE`) plus a one-shot `esp_timer` that
 * confirms a contact stayed continuously active for `debounce_us` (default 5 ms) before counting,
 * rejecting both make/break chatter and snap-back lever overshoot on the opposite contact with
 * ~5 ms latency and zero idle polling (tickless light-sleep compatible). Callbacks are coalesced
 * and dispatched on `MainLoop` in task context (never in ISR).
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
    uint32_t debounce_us = halpp::config::Knob::DEBOUNCE_US;  // 5 ms (SSCM110100 <= 5 ms chatter)
    Callback on_rotate = nullptr;
    void* ctx = nullptr;
    MainLoopBase* loop = &main_loop;  // Set to nullptr to disable async dispatch (use take_delta)
  };

  constexpr BidiSwitchKnob() = default;
  explicit constexpr BidiSwitchKnob(Config config)
      : config_(config),
        on_rotate_(config.on_rotate),
        ctx_(config.ctx),
        has_callback_(config.on_rotate != nullptr) {}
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
  // Useful for polling from LVGL indev callbacks when no async callback is registered.
  int32_t take_delta() { return pending_delta_.exchange(0, std::memory_order_acq_rel); }

  // Replaces (or clears with nullptr) the rotation callback at runtime without reinitializing
  // GPIO ISRs. Must be called from `config.loop` (main_loop) or before init(). Discards any
  // unconsumed delta from a previous subscriber so new screens start clean.
  void set_callback(Callback cb, void* ctx = nullptr);

  const Config& config() const { return config_; }

 private:
  struct ChannelState {
    gpio_num_t pin = GPIO_NUM_NC;
    int64_t active_since_us = 0;
    bool is_active = false;
    bool counted = false;
  };

  static void on_isr_a(void* arg);
  static void on_isr_b(void* arg);
  void handle_edge(ChannelState& ch, int32_t step);
  static void on_confirm_timer(void* arg);
  void check_and_arm_confirm_timer();
  static void dispatch_callback(void* arg);

  const Config config_{};
  Callback on_rotate_ = nullptr;
  void* ctx_ = nullptr;
  std::atomic<bool> has_callback_{false};

  portMUX_TYPE state_mux_ = portMUX_INITIALIZER_UNLOCKED;
  ChannelState ch_a_{};
  ChannelState ch_b_{};
  esp_timer_handle_t confirm_timer_ = nullptr;

  std::atomic<int32_t> count_{0};
  std::atomic<int32_t> pending_delta_{0};
  std::atomic<bool> dispatch_pending_{false};
  std::atomic<bool> timer_arm_pending_{false};

  // Declared last so ISR handlers are always detached before state is torn down.
  std::optional<GpioIsr> isr_a_;
  std::optional<GpioIsr> isr_b_;
};

}  // namespace halpp::gpio
