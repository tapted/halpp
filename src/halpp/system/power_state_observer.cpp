#include "halpp/system/power_state_observer.hpp"

#include <atomic>
#include <mutex>

namespace halpp {

namespace {

std::atomic<DisplayPowerState> current_display_state{DisplayPowerState::Awake};
std::recursive_mutex observer_mutex;
IntrusiveList<PowerStateObserver> power_observers;

}  // namespace

DisplayPowerState display_power_state() {
  return current_display_state.load(std::memory_order_acquire);
}

namespace detail {

void set_display_power_state(DisplayPowerState state, bool notify) {
  current_display_state.store(state, std::memory_order_release);
  if (!notify) return;
  std::lock_guard<std::recursive_mutex> lock(observer_mutex);
  power_observers.for_each([state](PowerStateObserver& obs) { obs.invoke(state); });
}

}  // namespace detail

void PowerStateObserver::observe(Callback cb, void* ctx) {
  std::lock_guard<std::recursive_mutex> lock(observer_mutex);
  reset();
  if (!cb) return;
  cb_ = cb;
  ctx_ = ctx;
  power_observers.push_back(*this);
}

void PowerStateObserver::reset() {
  std::lock_guard<std::recursive_mutex> lock(observer_mutex);
  power_observers.remove(*this);
  cb_ = nullptr;
  ctx_ = nullptr;
}

}  // namespace halpp
