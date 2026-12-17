#include "halpp/system/power_management.hpp"

#include <atomic>

namespace halpp {

bool screen_sleeping = false;
void (*set_touch_enabled_callback)(bool enabled) = nullptr;

namespace {

PowerManagementConfig pm_config{};
uint32_t current_timeout_ms = 20000;
std::atomic<uint32_t> lock_screen_fade{0};
std::atomic<uint32_t> lock_screen_off{0};

bool is_locked(PowerLock flag) {
  switch (flag) {
    case PowerLock::PreventScreenFade:
      return lock_screen_fade.load(std::memory_order_relaxed) > 0;
    case PowerLock::PreventScreenOff:
      return lock_screen_off.load(std::memory_order_relaxed) > 0;
    default:
      return false;
  }
}

}  // namespace

void init_power_management(const PowerManagementConfig& config) {
  pm_config = config;
  current_timeout_ms = config.inactivity_timeout_ms;
  screen_sleeping = false;
  detail::set_display_power_state(DisplayPowerState::Awake, /*notify=*/false);
}

bool wake_up_screen(int8_t /*level*/) {
  bool was_sleeping = screen_sleeping;
  if (screen_sleeping) {
    screen_sleeping = false;
    if (pm_config.on_sleep_state_changed) {
      pm_config.on_sleep_state_changed(false);
    }
    detail::set_display_power_state(DisplayPowerState::Awake);
    if (set_touch_enabled_callback) set_touch_enabled_callback(true);
  }
  return was_sleeping;
}

void power_save_set_timeout(uint32_t timeout_ms) {
  current_timeout_ms = timeout_ms;
}

void power_save_reset_timeout() {
  current_timeout_ms = pm_config.inactivity_timeout_ms;
}

void fade_screen_now() {
  if (!is_locked(PowerLock::PreventScreenFade) && !screen_sleeping) {
    if (set_touch_enabled_callback) set_touch_enabled_callback(false);
    screen_sleeping = true;
    if (pm_config.on_sleep_state_changed) {
      pm_config.on_sleep_state_changed(true);
    }
    detail::set_display_power_state(DisplayPowerState::FadingOut);
  }
}

void power_off_screen_now() {
  if (!screen_sleeping) {
    fade_screen_now();
  }
  if (!screen_sleeping || display_power_state() == DisplayPowerState::Off ||
      is_locked(PowerLock::PreventScreenOff)) {
    return;
  }
  detail::set_display_power_state(DisplayPowerState::Off);
}

ScopedPowerDisable::ScopedPowerDisable(PowerLock flags) : flags_(flags) {
  if (has_flag(flags_, PowerLock::PreventScreenFade))
    lock_screen_fade.fetch_add(1, std::memory_order_relaxed);
  if (has_flag(flags_, PowerLock::PreventScreenOff))
    lock_screen_off.fetch_add(1, std::memory_order_relaxed);
}

ScopedPowerDisable::~ScopedPowerDisable() {
  if (has_flag(flags_, PowerLock::PreventScreenFade))
    lock_screen_fade.fetch_sub(1, std::memory_order_relaxed);
  if (has_flag(flags_, PowerLock::PreventScreenOff))
    lock_screen_off.fetch_sub(1, std::memory_order_relaxed);
  if (has_flag(flags_, PowerLock::PreventScreenFade) ||
      has_flag(flags_, PowerLock::PreventScreenOff)) {
    wake_up_screen();
  }
}

}  // namespace halpp
