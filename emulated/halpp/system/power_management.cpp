#include "halpp/system/power_management.hpp"

namespace halpp {

bool screen_sleeping = false;
void (*set_touch_enabled_callback)(bool enabled) = nullptr;

namespace {
uint32_t default_timeout_ms = 20000;
uint32_t current_timeout_ms = 20000;
int lock_count = 0;
}  // namespace

void init_power_management(const PowerManagementConfig& config) {
  default_timeout_ms = config.inactivity_timeout_ms;
  current_timeout_ms = default_timeout_ms;
  screen_sleeping = false;
}

bool wake_up_screen(int8_t /*level*/) {
  bool was_sleeping = screen_sleeping;
  screen_sleeping = false;
  if (was_sleeping && set_touch_enabled_callback) set_touch_enabled_callback(true);
  return was_sleeping;
}

void power_save_set_timeout(uint32_t timeout_ms) {
  current_timeout_ms = timeout_ms;
}

void power_save_reset_timeout() {
  current_timeout_ms = default_timeout_ms;
}

void fade_screen_now() {
  if (lock_count == 0 && !screen_sleeping) {
    if (set_touch_enabled_callback) set_touch_enabled_callback(false);
    screen_sleeping = true;
  }
}

ScopedPowerDisable::ScopedPowerDisable(PowerLock flags) : flags_(flags) {
  ++lock_count;
}

ScopedPowerDisable::~ScopedPowerDisable() {
  if (lock_count > 0) {
    --lock_count;
  }
}

}  // namespace halpp
