#pragma once

#include <atomic>
#include <cstdint>

#include "espbase/esp_result.hpp"
#include "halpp/config.hpp"
#include "halpp/core/default_instance.hpp"

namespace halpp::gpio {

// Host / desktop emulation shim for BidiSwitchKnob.
// Matches the hardware API so shared application code stays free of #if LV_USE_SDL guards,
// and exposes inject_delta() for unit tests and desktop emulator input.
class BidiSwitchKnob : public DefaultInstance<BidiSwitchKnob> {
 public:
  using Callback = void (*)(int32_t delta, void* ctx);

  struct Config {
    bool active_low = halpp::config::Knob::ACTIVE_LOW;
    uint32_t debounce_us = halpp::config::Knob::DEBOUNCE_US;
    uint32_t reverse_lockout_us = halpp::config::Knob::REVERSE_LOCKOUT_US;
    Callback on_rotate = nullptr;
    void* ctx = nullptr;
  };

  constexpr BidiSwitchKnob() = default;
  explicit constexpr BidiSwitchKnob(Config config)
      : config_(config), on_rotate_(config.on_rotate), ctx_(config.ctx) {}
  ~BidiSwitchKnob() { reset(); }

  BidiSwitchKnob(const BidiSwitchKnob&) = delete;
  BidiSwitchKnob& operator=(const BidiSwitchKnob&) = delete;
  BidiSwitchKnob(BidiSwitchKnob&&) = delete;
  BidiSwitchKnob& operator=(BidiSwitchKnob&&) = delete;

  EspResult<> init() {
    initialized_ = true;
    pending_delta_.store(0, std::memory_order_relaxed);
    return ESP_OK;
  }

  EspResult<> reset() {
    initialized_ = false;
    pending_delta_.store(0, std::memory_order_relaxed);
    return ESP_OK;
  }

  bool is_initialized() const { return initialized_; }

  int32_t count() const { return count_.load(std::memory_order_relaxed); }
  void reset_count(int32_t value = 0) { count_.store(value, std::memory_order_relaxed); }
  int32_t take_delta() { return pending_delta_.exchange(0, std::memory_order_acq_rel); }

  void set_callback(Callback cb, void* ctx = nullptr) {
    on_rotate_ = cb;
    ctx_ = ctx;
    pending_delta_.store(0, std::memory_order_relaxed);
  }

  // Test / desktop emulator helper: simulates rotary detents (+CW, -CCW).
  void inject_delta(int32_t delta) {
    if (!initialized_ || delta == 0) return;
    count_.fetch_add(delta, std::memory_order_relaxed);
    if (on_rotate_) {
      on_rotate_(delta, ctx_);
    } else {
      pending_delta_.fetch_add(delta, std::memory_order_acq_rel);
    }
  }

  const Config& config() const { return config_; }

 private:
  const Config config_{};
  Callback on_rotate_ = nullptr;
  void* ctx_ = nullptr;
  bool initialized_ = false;
  std::atomic<int32_t> count_{0};
  std::atomic<int32_t> pending_delta_{0};
};

}  // namespace halpp::gpio
