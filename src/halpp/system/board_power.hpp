#pragma once

#include <cstdint>

namespace halpp {

enum class WakeSource : uint8_t {
  ColdBoot = 0,
  RtcAlarm,
  BootButton,
  PwrButton,
  Timer,
  Other,
};

struct DeepSleepConfig {
  bool wake_on_rtc = true;          // Wake on Power::PIN_RTC_INT (active-LOW)
  bool wake_on_boot = true;         // Wake on System::PIN_BOOT (active-LOW)
  bool wake_on_pwr = true;          // Wake on Power::PIN_PWR_BUTTON (active-LOW)
  uint64_t timer_wakeup_us = 0;     // Optional internal ESP32 RTC timer backup (0 = disabled)
  bool hold_vbat_latch = true;      // Hold Power::PIN_VBAT_LATCH active across deep sleep
  bool run_shutdown_registry = true;
};

/**
 * @brief Board-level power latch, switched peripheral rails, and deep-sleep helpers.
 *
 * Driven purely by compile-time halpp::config::Power / System / IndicatorLed constants.
 * Any unconfigured pin (GPIO_NUM_NC) compiles down to a safe no-op.
 */
class BoardPower {
 public:
  /**
   * @brief Latch the soft-power VBAT MOSFET immediately at boot.
   *
   * Releases any deep-sleep GPIO hold on Power::PIN_VBAT_LATCH and drives it active so the
   * board stays powered after the user releases the PWR button.
   */
  static void latch_vbat();

  /**
   * @brief Cut VBAT latch for ~0 uA hard power-off (wake via PWR button or USB VBUS).
   *
   * Runs ShutdownRegistry, disables peripheral rails, releases GPIO hold on PIN_VBAT_LATCH,
   * and drives it inactive. If USB VBUS keeps the MCU alive, falls back to deep sleep waking
   * on the PWR button.
   */
  [[noreturn]] static void power_off();

  /** @brief Switch the e-Paper 3.3V MOSFET rail (Power::PIN_EPD_POWER). */
  static void set_epd_power(bool on);

  /** @brief Switch the Audio island 3.3V/PAVCC MOSFET rail (Power::PIN_AUDIO_POWER). */
  static void set_audio_power(bool on);

  /** @brief Set the single-color GPIO status LED (IndicatorLed::PIN_STATUS_LED). */
  static void set_status_led(bool on);

  /** @brief Read whether Power::PIN_PWR_BUTTON is currently pressed. */
  static bool is_pwr_button_pressed();

  /** @brief Read whether System::PIN_BOOT is currently pressed. */
  static bool is_boot_button_pressed();

  /** @brief Decode the ESP-IDF sleep wakeup cause and EXT1 pin bitmask. */
  static WakeSource wakeup_source();

  /** @brief Human-readable label for a WakeSource (useful for logs & UI). */
  static const char* wakeup_source_name(WakeSource src);

  /**
   * @brief Cleanly power down peripherals, hold VBAT latch, arm wakeups, and enter deep sleep.
   */
  [[noreturn]] static void enter_deep_sleep(const DeepSleepConfig& cfg = {});
};

/** @brief Convenience free-function alias for BoardPower::wakeup_source_name(). */
inline const char* wake_source_name(WakeSource src) {
  return BoardPower::wakeup_source_name(src);
}

}  // namespace halpp
