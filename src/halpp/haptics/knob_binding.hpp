#pragma once

#include <concepts>
#include <cstdint>
#include <type_traits>

#include "halpp/gpio/bidi_switch_knob.hpp"
#include "halpp/haptics/drv2605.hpp"
#include "halpp/system/power_management.hpp"
#if __has_include(<lvgl.h>)
#include "halpp/display/display.hpp"
#endif

namespace halpp::haptics {

// Outcome of stepping a rotary-knob target.
enum class StepResult : uint8_t {
  Ignored,  // Target is inactive/hidden — play no haptic feedback.
  Moved,    // Target advanced — play `TargetOptions::tick`.
  Endstop,  // Target is active but clamped at a boundary — play `TargetOptions::endstop`.
};

// Any widget or adapter that can be stepped by a rotary knob.
// `step(int32_t delta)` may return either `StepResult` or `bool` (where `true` -> `Moved`,
// `false` -> `Ignored` / `Endstop` when active).
template <typename T>
concept SteppableTarget = requires(T& t, int32_t delta) {
  { t.step(delta) } -> std::convertible_to<bool>;
} || requires(T& t, int32_t delta) {
  { t.step(delta) } -> std::same_as<StepResult>;
};

// Optional visibility protocol (duck-typed so halpp stays free of any UI library dependency).
// If a target exposes `operator bool()` and `is_hidden()`, KnobBinding skips hidden/detached
// targets automatically without triggering haptic feedback.
template <typename T>
concept VisibilityCheckable = requires(const T& t) {
  { static_cast<bool>(t) } -> std::same_as<bool>;
  { t.is_hidden() } -> std::convertible_to<bool>;
};

/**
 * @brief Zero-allocation RAII binding from `BidiSwitchKnob` to any `SteppableTarget` (or raw
 * callback) with optional DRV2605 haptic feedback and screen wake.
 *
 * Lifetime rule: `bind_target(target)` stores a non-owning pointer to `target`. Declare
 * `KnobBinding` as a member *after* the target (or call `reset()` before tearing down the target)
 * so `~KnobBinding()` always unbinds the knob before `target` is destroyed.
 *
 * Example (binding directly to a widget whose `step(int32_t)` returns `bool`):
 * @code
 *   ui::Roller roller_;
 *   halpp::haptics::KnobBinding roller_knob_;  // declared after roller_
 *   // ...
 *   roller_knob_.bind_target(roller_);
 * @endcode
 *
 * For custom behavior (clamping, scaling, end-stop feedback, or wrapping a widget without
 * `step()`), store a small value-member adapter alongside `KnobBinding` and pass it by reference.
 */
class KnobBinding {
 public:
  using Callback = halpp::gpio::BidiSwitchKnob::Callback;
  using Effect = Drv2605::Effect;

  struct TargetOptions {
    Effect tick = Effect::SharpTick1;
    Effect endstop = Effect::None;
    bool wake_screen = true;
    bool lock_display = true;
    bool invert = false;
  };

  constexpr KnobBinding() = default;
  ~KnobBinding() { reset(); }

  KnobBinding(const KnobBinding&) = delete;
  KnobBinding& operator=(const KnobBinding&) = delete;
  KnobBinding(KnobBinding&&) = delete;
  KnobBinding& operator=(KnobBinding&&) = delete;

  // Binds the default rotary knob to `target` with zero heap allocation via a static trampoline.
  // Safe no-op on boards without a BidiSwitchKnob or DRV2605.
  template <SteppableTarget Target>
  void bind_target(Target& target, TargetOptions opts) {
    target_ = &target;
    step_fn_ = &trampoline<Target>;
    opts_ = opts;
    bind(&KnobBinding::on_target_rotate, this);
  }

  template <SteppableTarget Target>
  void bind_target(Target& target) {
    bind_target(target, TargetOptions{});
  }

  void bind(Callback cb, void* ctx = nullptr) {
    if (!halpp::gpio::BidiSwitchKnob::has_default_instance()) {
      bound_ = false;
      return;
    }
    halpp::gpio::BidiSwitchKnob::default_instance().set_callback(cb, ctx);
    bound_ = (cb != nullptr);
  }

  void reset() {
    if (!bound_) return;
    if (halpp::gpio::BidiSwitchKnob::has_default_instance()) {
      halpp::gpio::BidiSwitchKnob::default_instance().set_callback(nullptr, nullptr);
    }
    bound_ = false;
    target_ = nullptr;
    step_fn_ = nullptr;
  }

  bool is_bound() const { return bound_; }

 private:
  template <SteppableTarget Target>
  static StepResult trampoline(void* ptr, int32_t delta) {
    auto& target = *static_cast<Target*>(ptr);
    if constexpr (VisibilityCheckable<Target>) {
      if (!static_cast<bool>(target) || target.is_hidden()) {
        return StepResult::Ignored;
      }
    }
    if constexpr (std::same_as<decltype(target.step(delta)), StepResult>) {
      return target.step(delta);
    } else {
      return target.step(delta) ? StepResult::Moved : StepResult::Endstop;
    }
  }

  static void on_target_rotate(int32_t delta, void* ctx) {
    auto* self = static_cast<KnobBinding*>(ctx);
    if (!self || !self->target_ || !self->step_fn_ || delta == 0) return;

    if (self->opts_.wake_screen) {
      halpp::wake_up_screen();
    }

    const int32_t effective_delta = self->opts_.invert ? -delta : delta;
    StepResult res = StepResult::Ignored;
#if __has_include(<lvgl.h>)
    if (self->opts_.lock_display) {
      halpp::Display::Guard lock;
      res = self->step_fn_(self->target_, effective_delta);
    } else {
      res = self->step_fn_(self->target_, effective_delta);
    }
#else
    res = self->step_fn_(self->target_, effective_delta);
#endif

    if (res == StepResult::Moved && self->opts_.tick != Effect::None) {
      Drv2605::try_play(self->opts_.tick);
    } else if (res == StepResult::Endstop && self->opts_.endstop != Effect::None) {
      Drv2605::try_play(self->opts_.endstop);
    }
  }

  void* target_ = nullptr;
  StepResult (*step_fn_)(void*, int32_t) = nullptr;
  TargetOptions opts_{};
  bool bound_ = false;
};

}  // namespace halpp::haptics
