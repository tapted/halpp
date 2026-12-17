#pragma once

#include <cstdint>

#include "halpp/system/power_state_observer.hpp"

namespace halpp {

struct PowerManagementConfig {
  uint32_t inactivity_timeout_ms = 20000;   // 0 = disabled
  uint32_t fade_in_ms = 200;                // Fade-in duration when waking up
  uint32_t fade_out_ms = 500;               // Fade-out duration when dimming/sleeping
  uint32_t display_off_delay_ms = 200;      // 0 = stay dimmed (do not cut backlight power)
  uint8_t dim_backlight_level = 0;          // Target backlight level when sleeping/dimmed
  bool disable_touch_on_sleep = true;       // False keeps touch active to wake on tap
  uint32_t radio_sleep_timeout_ms = 60000;  // 0 = disabled
  uint32_t hibernate_timeout_ms = 300000;   // 0 = disabled
  void (*on_sleep_state_changed)(bool sleeping) = nullptr;
  void (*on_hibernate)(uint32_t seconds) = nullptr;
};

extern bool screen_sleeping;
extern void (*set_touch_enabled_callback)(bool enabled);

void init_power_management(const PowerManagementConfig& config = {});

bool wake_up_screen(int8_t level = -1);  // Returns true if we woke the screen up from sleep mode
void power_save_set_timeout(uint32_t timeout_ms);
void power_save_reset_timeout();
void fade_screen_now();
void power_off_screen_now();

enum class PowerLock : uint8_t {
  None = 0,
  PreventScreenFade = 1 << 0,
  PreventScreenOff = 1 << 1,
  PreventWifiOff = 1 << 2,
  PreventHibernate = 1 << 3,
  PreventAll = 0x0F
};

constexpr PowerLock operator|(PowerLock a, PowerLock b) {
  return static_cast<PowerLock>(static_cast<uint8_t>(a) | static_cast<uint8_t>(b));
}
constexpr PowerLock operator&(PowerLock a, PowerLock b) {
  return static_cast<PowerLock>(static_cast<uint8_t>(a) & static_cast<uint8_t>(b));
}
constexpr bool has_flag(PowerLock mask, PowerLock flag) {
  return (mask & flag) != PowerLock::None;
}

class ScopedPowerDisable {
 public:
  explicit ScopedPowerDisable(PowerLock flags = PowerLock::PreventAll);
  ~ScopedPowerDisable();

  ScopedPowerDisable(const ScopedPowerDisable&) = delete;
  ScopedPowerDisable& operator=(const ScopedPowerDisable&) = delete;

 private:
  PowerLock flags_;
};

class PowerSaveTokenHolder {
 public:
  virtual ~PowerSaveTokenHolder() = default;
  virtual void keep_screen_awake(bool awake) = 0;
};

class ScopedPowerMode {
 public:
  enum WasSleeping : uint8_t { WAS_ALREADY_AWAKE, WAS_ASLEEP };

  // Instantiating this class overrides the global sleep timer.
  // Example: ScopedPowerMode(3000, true) sets a 3-second timeout and immediately sleeps.
  ScopedPowerMode(uint32_t custom_timeout_ms, bool start_asleep = false) {
    power_save_set_timeout(custom_timeout_ms);
    if (start_asleep) {
      fade_screen_now();
    }
  }

  // Destruction automatically repairs the system state.
  ~ScopedPowerMode() {
    power_save_reset_timeout();
    wake_up_screen();  // Ensure we don't leave the user in the dark
  }

  ScopedPowerMode(const ScopedPowerMode&) = delete;
  ScopedPowerMode& operator=(const ScopedPowerMode&) = delete;

  void sleep() { fade_screen_now(); }

  // Returns whether the screen was already sleeping (WAS_ASLEEP) and is now awake.
  WasSleeping wake_temporarily(int8_t level = 40) {
    return wake_up_screen(level) ? WAS_ASLEEP : WAS_ALREADY_AWAKE;
  }
};

}  // namespace halpp
