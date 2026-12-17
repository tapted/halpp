#pragma once

#include <cstdint>

#include "espbase/intrusive_list.hpp"
#include "espbase/trampoline.hpp"

namespace halpp {

enum class DisplayPowerState : uint8_t {
  Awake,      // Display is on (woke up / fading in)
  FadingOut,  // Inactivity timeout or fade_screen_now(): backlight fade-out started
  Off,        // Fade-out completed and backlight power has been cut
};

DisplayPowerState display_power_state();

namespace detail {
void set_display_power_state(DisplayPowerState state, bool notify = true);
}  // namespace detail

// RAII observer for DisplayPowerState transitions (Awake -> FadingOut -> Off -> Awake).
// Zero heap allocation (backed by espbase's IntrusiveList). Callbacks may fire from the
// esp_timer task, so keep callbacks lightweight and defer heavy/UI work (e.g. Display::Guard,
// deep sleep) to main_loop.
class PowerStateObserver : public IntrusiveNode<PowerStateObserver> {
 public:
  using Callback = void (*)(DisplayPowerState state, void* ctx);

  PowerStateObserver() = default;
  explicit PowerStateObserver(Callback cb, void* ctx = nullptr) { observe(cb, ctx); }
  ~PowerStateObserver() { reset(); }

  PowerStateObserver(const PowerStateObserver&) = delete;
  PowerStateObserver& operator=(const PowerStateObserver&) = delete;
  PowerStateObserver(PowerStateObserver&&) = delete;
  PowerStateObserver& operator=(PowerStateObserver&&) = delete;

  // Bind or rebind to a callback (unregisters any previous binding first).
  void observe(Callback cb, void* ctx = nullptr);

  // Convenience overload for member functions: observer.observe<&MyClass::on_power>(this);
  template <auto MemFn, typename T>
    requires ::detail::MemberCallbackFor<decltype(MemFn), T>
  void observe(T* instance) {
    using ExpectedPtr = typename ::detail::mem_fn_traits<decltype(MemFn)>::expected_ptr;
    observe(
        [](DisplayPowerState state, void* ctx) {
          (static_cast<ExpectedPtr>(ctx)->*MemFn)(state);
        },
        ::detail::erase_member_ptr<MemFn>(instance));
  }

  void reset();

 private:
  friend void detail::set_display_power_state(DisplayPowerState state, bool notify);

  void invoke(DisplayPowerState state) const {
    if (cb_) cb_(state, ctx_);
  }

  Callback cb_ = nullptr;
  void* ctx_ = nullptr;
};

}  // namespace halpp
