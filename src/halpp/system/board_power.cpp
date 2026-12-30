#include "halpp/system/board_power.hpp"

#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <esp_idf_version.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_sleep.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <soc/soc_caps.h>

#include "espbase/shutdown_registry.hpp"
#include "halpp/config.hpp"

static constexpr char TAG[] = "halpp::BoardPower";

namespace halpp {
namespace {

uint64_t s_configured_outputs = 0;

void configure_output_level(gpio_num_t pin, int level) {
  if (pin == GPIO_NUM_NC) return;
  const uint64_t bit = 1ULL << static_cast<uint32_t>(pin);
  gpio_hold_dis(pin);
  if ((s_configured_outputs & bit) == 0) {
    if (rtc_gpio_is_valid_gpio(pin)) {
      rtc_gpio_deinit(pin);
    }
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = bit;
    cfg.mode = GPIO_MODE_OUTPUT;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&cfg);
    s_configured_outputs |= bit;
  }
  gpio_set_level(pin, level);
}

bool read_active_button(gpio_num_t pin, bool active_low) {
  if (pin == GPIO_NUM_NC) return false;
  if (rtc_gpio_is_valid_gpio(pin)) {
    rtc_gpio_deinit(pin);
  }
  gpio_set_direction(pin, GPIO_MODE_INPUT);
  int level = gpio_get_level(pin);
  return active_low ? (level == 0) : (level != 0);
}

}  // namespace

void BoardPower::latch_vbat() {
  if constexpr (config::Power::PIN_VBAT_LATCH != GPIO_NUM_NC) {
    constexpr int active_level = config::Power::VBAT_LATCH_ACTIVE_HIGH ? 1 : 0;
    configure_output_level(config::Power::PIN_VBAT_LATCH, active_level);
    // Hold immediately so automatic light sleep (sleep_gpio isolation) cannot float VBAT_LATCH.
    gpio_hold_en(config::Power::PIN_VBAT_LATCH);
    ESP_LOGI(TAG, "Latched VBAT on GPIO %d (level=%d, held)",
             static_cast<int>(config::Power::PIN_VBAT_LATCH), active_level);
  }
}

void BoardPower::set_epd_power(bool on) {
  if constexpr (config::Power::PIN_EPD_POWER != GPIO_NUM_NC) {
    const int level = on ? (config::Power::EPD_POWER_ACTIVE_LOW ? 0 : 1)
                         : (config::Power::EPD_POWER_ACTIVE_LOW ? 1 : 0);
    configure_output_level(config::Power::PIN_EPD_POWER, level);
    // Hold while powered ON so automatic light sleep cannot float the MOSFET gate and drop 3V3
    // mid-refresh; when OFF, configure_output_level() has already released hold.
    if (on) {
      gpio_hold_en(config::Power::PIN_EPD_POWER);
    }
  }
}

void BoardPower::set_audio_power(bool on) {
  if constexpr (config::Power::PIN_AUDIO_POWER != GPIO_NUM_NC) {
    const int level = on ? (config::Power::AUDIO_POWER_ACTIVE_LOW ? 0 : 1)
                         : (config::Power::AUDIO_POWER_ACTIVE_LOW ? 1 : 0);
    configure_output_level(config::Power::PIN_AUDIO_POWER, level);
    if (on) {
      gpio_hold_en(config::Power::PIN_AUDIO_POWER);
    }
  }
}

void BoardPower::set_status_led(bool on) {
  if constexpr (config::IndicatorLed::PIN_STATUS_LED != GPIO_NUM_NC) {
    const int level = on ? (config::IndicatorLed::STATUS_LED_ACTIVE_LOW ? 0 : 1)
                         : (config::IndicatorLed::STATUS_LED_ACTIVE_LOW ? 1 : 0);
    configure_output_level(config::IndicatorLed::PIN_STATUS_LED, level);
  }
}

bool BoardPower::is_pwr_button_pressed() {
  return read_active_button(config::Power::PIN_PWR_BUTTON, config::Power::PWR_BUTTON_ACTIVE_LOW);
}

bool BoardPower::is_boot_button_pressed() {
  return read_active_button(config::System::PIN_BOOT, true);
}

WakeSource BoardPower::wakeup_source() {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
  const uint32_t causes = esp_sleep_get_wakeup_causes();
  if (causes == 0 || (causes & BIT(ESP_SLEEP_WAKEUP_UNDEFINED))) {
    return WakeSource::ColdBoot;
  }
#if SOC_PM_SUPPORT_EXT1_WAKEUP
  if (causes & BIT(ESP_SLEEP_WAKEUP_EXT1)) {
    const uint64_t status = esp_sleep_get_ext1_wakeup_status();
    if constexpr (config::Power::PIN_RTC_INT != GPIO_NUM_NC) {
      if (status & (1ULL << static_cast<uint32_t>(config::Power::PIN_RTC_INT))) {
        return WakeSource::RtcAlarm;
      }
    }
    if constexpr (config::System::PIN_BOOT != GPIO_NUM_NC) {
      if (status & (1ULL << static_cast<uint32_t>(config::System::PIN_BOOT))) {
        return WakeSource::BootButton;
      }
    }
    if constexpr (config::Power::PIN_PWR_BUTTON != GPIO_NUM_NC) {
      if (status & (1ULL << static_cast<uint32_t>(config::Power::PIN_PWR_BUTTON))) {
        return WakeSource::PwrButton;
      }
    }
    return WakeSource::Other;
  }
#endif
  if (causes & BIT(ESP_SLEEP_WAKEUP_TIMER)) {
    return WakeSource::Timer;
  }
  return WakeSource::Other;
#else
  const esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  switch (cause) {
    case ESP_SLEEP_WAKEUP_UNDEFINED:
      return WakeSource::ColdBoot;
    case ESP_SLEEP_WAKEUP_TIMER:
      return WakeSource::Timer;
#if SOC_PM_SUPPORT_EXT1_WAKEUP
    case ESP_SLEEP_WAKEUP_EXT1: {
      const uint64_t status = esp_sleep_get_ext1_wakeup_status();
      if constexpr (config::Power::PIN_RTC_INT != GPIO_NUM_NC) {
        if (status & (1ULL << static_cast<uint32_t>(config::Power::PIN_RTC_INT))) {
          return WakeSource::RtcAlarm;
        }
      }
      if constexpr (config::System::PIN_BOOT != GPIO_NUM_NC) {
        if (status & (1ULL << static_cast<uint32_t>(config::System::PIN_BOOT))) {
          return WakeSource::BootButton;
        }
      }
      if constexpr (config::Power::PIN_PWR_BUTTON != GPIO_NUM_NC) {
        if (status & (1ULL << static_cast<uint32_t>(config::Power::PIN_PWR_BUTTON))) {
          return WakeSource::PwrButton;
        }
      }
      return WakeSource::Other;
    }
#endif
    default:
      return WakeSource::Other;
  }
#endif
}

const char* BoardPower::wakeup_source_name(WakeSource src) {
  switch (src) {
    case WakeSource::ColdBoot:
      return "Cold Boot";
    case WakeSource::RtcAlarm:
      return "RTC Alarm";
    case WakeSource::BootButton:
      return "BOOT Key";
    case WakeSource::PwrButton:
      return "PWR Key";
    case WakeSource::Timer:
      return "Timer";
    case WakeSource::Other:
    default:
      return "Other";
  }
}

void BoardPower::enter_deep_sleep(const DeepSleepConfig& cfg) {
  if (cfg.run_shutdown_registry) {
    ShutdownRegistry::shutdown_all();
  }

  set_epd_power(false);
  set_audio_power(false);
  set_status_led(false);

  // Hold VBAT latch across deep sleep (only this pin — avoid global digital hold so SPI/I2C
  // outputs float cleanly and cannot back-power unpowered peripheral rails).
  if constexpr (config::Power::PIN_VBAT_LATCH != GPIO_NUM_NC) {
    if (cfg.hold_vbat_latch) {
      constexpr int active_level = config::Power::VBAT_LATCH_ACTIVE_HIGH ? 1 : 0;
      configure_output_level(config::Power::PIN_VBAT_LATCH, active_level);
      gpio_hold_en(config::Power::PIN_VBAT_LATCH);
    } else {
      gpio_hold_dis(config::Power::PIN_VBAT_LATCH);
    }
  }

  // Clear any wakeup sources left armed by automatic light sleep (e.g., FreeRTOS tickless idle
  // arms ESP_SLEEP_WAKEUP_TIMER for the next tick/timer) before configuring deep-sleep wakeups.
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);

#if SOC_PM_SUPPORT_EXT1_WAKEUP
  uint64_t ext1_mask = 0;
  auto add_wake_pin = [&](gpio_num_t pin, bool enabled) {
    if (!enabled || pin == GPIO_NUM_NC) return;
    if (!rtc_gpio_is_valid_gpio(pin)) {
      ESP_LOGW(TAG, "Wake pin GPIO %d is not an RTC GPIO; skipping EXT1", static_cast<int>(pin));
      return;
    }
    // Configure internal RTC pull-up so open-drain lines without an external pull-up resistor
    // (such as PCF85063ATL INT on GPIO 5) do not float LOW and cause immediate wakeups.
    rtc_gpio_init(pin);
    rtc_gpio_set_direction(pin, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pulldown_dis(pin);
    rtc_gpio_pullup_en(pin);
    ext1_mask |= (1ULL << static_cast<uint32_t>(pin));
  };
  add_wake_pin(config::Power::PIN_RTC_INT, cfg.wake_on_rtc);
  add_wake_pin(config::System::PIN_BOOT, cfg.wake_on_boot);
  add_wake_pin(config::Power::PIN_PWR_BUTTON, cfg.wake_on_pwr);

  if (ext1_mask != 0) {
    // Keep RTC_PERIPH powered so internal RTC GPIO pull-ups remain active in deep sleep.
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
    esp_rom_delay_us(50);

    const int rtc_lvl = (config::Power::PIN_RTC_INT != GPIO_NUM_NC)
                            ? rtc_gpio_get_level(config::Power::PIN_RTC_INT)
                            : -1;
    const int boot_lvl = (config::System::PIN_BOOT != GPIO_NUM_NC)
                             ? rtc_gpio_get_level(config::System::PIN_BOOT)
                             : -1;
    const int pwr_lvl = (config::Power::PIN_PWR_BUTTON != GPIO_NUM_NC)
                            ? rtc_gpio_get_level(config::Power::PIN_PWR_BUTTON)
                            : -1;
    ESP_LOGI(TAG, "EXT1 wake levels before sleep: rtc_int=%d boot=%d pwr=%d", rtc_lvl, boot_lvl,
             pwr_lvl);

    esp_err_t err = esp_sleep_enable_ext1_wakeup_io(ext1_mask, ESP_EXT1_WAKEUP_ANY_LOW);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "esp_sleep_enable_ext1_wakeup_io(0x%llx) failed: %s",
               static_cast<unsigned long long>(ext1_mask), esp_err_to_name(err));
    }
  }
#endif

  if (cfg.timer_wakeup_us > 0) {
    esp_sleep_enable_timer_wakeup(cfg.timer_wakeup_us);
  }

  ESP_LOGI(TAG, "Entering deep sleep (hold_vbat=%d, timer_us=%llu)", cfg.hold_vbat_latch ? 1 : 0,
           static_cast<unsigned long long>(cfg.timer_wakeup_us));
  esp_deep_sleep_start();
}

void BoardPower::power_off() {
  ESP_LOGI(TAG, "Powering off board (cutting VBAT latch)...");
  ShutdownRegistry::shutdown_all();

  set_epd_power(false);
  set_audio_power(false);
  set_status_led(false);

  if constexpr (config::Power::PIN_VBAT_LATCH != GPIO_NUM_NC) {
    constexpr int inactive_level = config::Power::VBAT_LATCH_ACTIVE_HIGH ? 0 : 1;
    configure_output_level(config::Power::PIN_VBAT_LATCH, inactive_level);
    vTaskDelay(pdMS_TO_TICKS(100));
  }

  // If USB VBUS is attached, VSYS remains powered even after cutting VBAT.
  // Enter deep sleep waking only on PWR button until unplugged or turned back on.
  DeepSleepConfig fallback_cfg = {
      .wake_on_rtc = false,
      .wake_on_boot = false,
      .wake_on_pwr = true,
      .timer_wakeup_us = 0,
      .hold_vbat_latch = false,
      .run_shutdown_registry = false,
  };
  enter_deep_sleep(fallback_cfg);
}

}  // namespace halpp
