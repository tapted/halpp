#include "halpp/system/power_management.hpp"

#include <atomic>
#if __has_include(<esp_wifi.h>)
#include <esp_wifi.h>
#endif

#include "espbase/esp_timer.hpp"
#include "halpp/display/display.hpp"

// Optional legacy embedder hook for deep sleep (used if PowerManagementConfig::on_hibernate is null).
[[gnu::weak]] void deep_sleep_for_seconds(uint32_t seconds);

namespace halpp {

static constexpr const char TAG[] = "PowerManager";

static PowerManagementConfig pm_config{};

static std::atomic<uint32_t> lock_screen_fade{0};
static std::atomic<uint32_t> lock_screen_off{0};
static std::atomic<uint32_t> lock_wifi_off{0};
static std::atomic<uint32_t> lock_hibernate{0};

static EspTimer sleep_timer;
static EspTimer screen_poweroff_timer;
static EspTimer radio_timer;
static EspTimer hibernate_timer;

static uint32_t current_timeout_ms{20000};
static uint8_t saved_backlight{100};

#if __has_include(<esp_wifi.h>)
static bool radio_sleeping{false};
#endif

bool screen_sleeping{false};
void (*set_touch_enabled_callback)(bool enabled) = nullptr;

static void push_locks(PowerLock flags) {
  if (has_flag(flags, PowerLock::PreventScreenFade))
    lock_screen_fade.fetch_add(1, std::memory_order_relaxed);
  if (has_flag(flags, PowerLock::PreventScreenOff))
    lock_screen_off.fetch_add(1, std::memory_order_relaxed);
  if (has_flag(flags, PowerLock::PreventWifiOff))
    lock_wifi_off.fetch_add(1, std::memory_order_relaxed);
  if (has_flag(flags, PowerLock::PreventHibernate))
    lock_hibernate.fetch_add(1, std::memory_order_relaxed);
}

static void pop_locks(PowerLock flags) {
  if (has_flag(flags, PowerLock::PreventScreenFade))
    lock_screen_fade.fetch_sub(1, std::memory_order_relaxed);
  if (has_flag(flags, PowerLock::PreventScreenOff))
    lock_screen_off.fetch_sub(1, std::memory_order_relaxed);
  if (has_flag(flags, PowerLock::PreventWifiOff))
    lock_wifi_off.fetch_sub(1, std::memory_order_relaxed);
  if (has_flag(flags, PowerLock::PreventHibernate))
    lock_hibernate.fetch_sub(1, std::memory_order_relaxed);
}

static bool is_locked(PowerLock flag) {
  switch (flag) {
    case PowerLock::PreventScreenFade:
      return lock_screen_fade.load(std::memory_order_relaxed) > 0;
    case PowerLock::PreventScreenOff:
      return lock_screen_off.load(std::memory_order_relaxed) > 0;
    case PowerLock::PreventWifiOff:
      return lock_wifi_off.load(std::memory_order_relaxed) > 0;
    case PowerLock::PreventHibernate:
      return lock_hibernate.load(std::memory_order_relaxed) > 0;
    default:
      return false;
  }
}

static void on_sleep_timeout() {
  if (is_locked(PowerLock::PreventScreenFade)) {
    if (current_timeout_ms > 0) sleep_timer.start_once(current_timeout_ms);
    return;
  }

  if (!screen_sleeping) {
    if (pm_config.disable_touch_on_sleep && set_touch_enabled_callback) {
      set_touch_enabled_callback(false);
    }

    screen_sleeping = true;
    saved_backlight = Display::instance().get_backlight();
    Display::instance().set_backlight(BacklightState::On, pm_config.dim_backlight_level,
                                      static_cast<int>(pm_config.fade_out_ms));

    if (pm_config.on_sleep_state_changed) {
      pm_config.on_sleep_state_changed(true);
    }
    detail::set_display_power_state(DisplayPowerState::FadingOut);

    if (pm_config.display_off_delay_ms > 0) {
      // Wait for fade-out to complete before cutting backlight power
      screen_poweroff_timer.start_once(pm_config.fade_out_ms + pm_config.display_off_delay_ms);
    }
  }
}

static void on_screen_poweroff_timeout() {
  if (!screen_sleeping || display_power_state() == DisplayPowerState::Off ||
      is_locked(PowerLock::PreventScreenOff)) {
    return;  // Woke up mid-fade, already off, or hardware shutdown locked; leave panel on
  }
  Display::instance().set_backlight(BacklightState::Off, 0);
  detail::set_display_power_state(DisplayPowerState::Off);
}

static void on_radio_timeout() {
  if (pm_config.radio_sleep_timeout_ms == 0) return;

  if (is_locked(PowerLock::PreventWifiOff)) {
    radio_timer.start_once(pm_config.radio_sleep_timeout_ms);
    return;
  }

#if __has_include(<esp_wifi.h>)
  if (!radio_sleeping) {
    radio_sleeping = true;
    esp_wifi_stop();
  }
#endif
}

static void on_hibernate_timeout() {
  if (pm_config.hibernate_timeout_ms == 0) return;

  if (is_locked(PowerLock::PreventHibernate)) {
    hibernate_timer.start_once(pm_config.hibernate_timeout_ms);
    return;
  }

  if (pm_config.on_hibernate) {
    pm_config.on_hibernate(0);
  } else if (deep_sleep_for_seconds) {
    deep_sleep_for_seconds(0);
  }
}

void init_power_management(const PowerManagementConfig& config) {
  pm_config = config;
  screen_sleeping = false;
  detail::set_display_power_state(DisplayPowerState::Awake, /*notify=*/false);

  // Bind the callbacks directly to the timers without allocations
  sleep_timer.create<&on_sleep_timeout>("sleep_tmr");
  screen_poweroff_timer.create<&on_screen_poweroff_timeout>("scr_off_tmr");
  radio_timer.create<&on_radio_timeout>("radio_tmr");
  hibernate_timer.create<&on_hibernate_timeout>("hib_tmr");

  power_save_reset_timeout();
  if (pm_config.radio_sleep_timeout_ms > 0) {
    radio_timer.start_once(pm_config.radio_sleep_timeout_ms);
  }
  if (pm_config.hibernate_timeout_ms > 0) {
    hibernate_timer.start_once(pm_config.hibernate_timeout_ms);
  }
}

bool wake_up_screen(int8_t level) {
#if __has_include(<esp_wifi.h>)
  // 1. Wake the radio immediately if it was asleep
  if (radio_sleeping) {
    radio_sleeping = false;
    esp_wifi_start();
    ESP_LOGI(TAG, "Wi-Fi radio powered back up.");
  }
#endif

  bool screen_was_sleeping = screen_sleeping;
  if (screen_sleeping) {
    screen_sleeping = false;

    // Abort the hardware shutdown if we caught it mid-fade
    screen_poweroff_timer.stop();

    const bool was_off = (display_power_state() == DisplayPowerState::Off);

    if (pm_config.on_sleep_state_changed) {
      pm_config.on_sleep_state_changed(false);
    }
    detail::set_display_power_state(DisplayPowerState::Awake);

    // Flush any UI updates triggered by the Awake transition (e.g. widgets that paused
    // rendering while Off) into panel GRAM before the backlight begins fading in.
    if (was_off) {
      Display::instance().refresh_now();
    }

    // Fade the backlight back to its previous brightness
    uint8_t target_backlight = (level >= 0) ? static_cast<uint8_t>(level) : saved_backlight;
    Display::instance().set_backlight(BacklightState::On, target_backlight,
                                      static_cast<int>(pm_config.fade_in_ms));

    if (pm_config.disable_touch_on_sleep && set_touch_enabled_callback) {
      set_touch_enabled_callback(true);
    }
  }

  // 3. Reset the sleep, radio, and hibernate timers
  if (current_timeout_ms > 0) {
    sleep_timer.start_once(current_timeout_ms);
  }
  if (pm_config.radio_sleep_timeout_ms > 0) {
    radio_timer.start_once(pm_config.radio_sleep_timeout_ms);
  }
  if (pm_config.hibernate_timeout_ms > 0) {
    hibernate_timer.start_once(pm_config.hibernate_timeout_ms);
  }

  return screen_was_sleeping;
}

void power_save_set_timeout(uint32_t timeout_ms) {
  current_timeout_ms = timeout_ms;
  if (current_timeout_ms == 0) {
    sleep_timer.stop();
  } else if (!screen_sleeping) {
    sleep_timer.start_once(current_timeout_ms);
  }
}

void power_save_reset_timeout() {
  power_save_set_timeout(pm_config.inactivity_timeout_ms);
}

void fade_screen_now() {
  if (!screen_sleeping) {
    on_sleep_timeout();
  }
}

void power_off_screen_now() {
  screen_poweroff_timer.stop();
  if (!screen_sleeping) {
    on_sleep_timeout();
    screen_poweroff_timer.stop();
  }
  on_screen_poweroff_timeout();
}

ScopedPowerDisable::ScopedPowerDisable(PowerLock flags) : flags_(flags) {
  push_locks(flags_);
}

ScopedPowerDisable::~ScopedPowerDisable() {
  pop_locks(flags_);
  // Act as though the screen was just touched, resetting all the timers. Otherwise, the system
  // might go back to sleep immediately, interrupting whatever event just happened to cause the
  // last lock to be released.
  if (has_flag(flags_, PowerLock::PreventScreenFade) ||
      has_flag(flags_, PowerLock::PreventScreenOff)) {
    wake_up_screen();
  }
}

}  // namespace halpp
