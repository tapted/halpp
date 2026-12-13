#include "halpp/display/backlight.hpp"

#include <cmath>
#include <driver/ledc.h>
#include <esp_log.h>
#include <soc/clk_tree_defs.h>

#include "halpp/config.hpp"

static constexpr const char TAG[] = "BACKLIGHT";

namespace halpp::display {

static ledc_clk_cfg_t get_ledc_clk_cfg(config::Display::ClockSource clock_source,
                                       uint32_t* src_clk_freq) {
  switch (clock_source) {
    case config::Display::ClockSource::AUTO:
      *src_clk_freq = 0;
      return LEDC_AUTO_CLK;
    case config::Display::ClockSource::PLL:
      *src_clk_freq = 0;
#if CONFIG_IDF_TARGET_ESP32C6
      return LEDC_USE_PLL_DIV_CLK;
#else
      return LEDC_AUTO_CLK;
#endif
    case config::Display::ClockSource::RTC:
      *src_clk_freq = SOC_CLK_RC_FAST_FREQ_APPROX;
      return LEDC_USE_RC_FAST_CLK;
    case config::Display::ClockSource::XTAL:
      *src_clk_freq = 40000000;  // 40 MHz for XTAL
      return LEDC_USE_XTAL_CLK;
  }
  *src_clk_freq = 0;
  return LEDC_AUTO_CLK;
}

EspResult<> Backlight::begin() {
  if (channel_) {
    return ESP_OK;  // Already initialized
  }
  if (config::Display::PIN_BACKLIGHT_PWM == GPIO_NUM_NC) {
    return ESP_ERR_NOT_SUPPORTED;  // No backlight pin defined
  }
  ESP_LOGD(TAG, "Initializing backlight...");

  uint32_t src_clk_freq = 0;
  ledc_clk_cfg_t clk_cfg = get_ledc_clk_cfg(config::Display::BACKLIGHT_CLOCK_SOURCE, &src_clk_freq);
  uint32_t resolution = LEDC_TIMER_8_BIT;
  if (src_clk_freq != 0) {
    resolution =
        ledc_find_suitable_duty_resolution(src_clk_freq, config::Display::BACKLIGHT_LEDC_FREQ);
  }
  max_duty_ = (1 << resolution) - 1;

  EspResult<Timer> timer_res = Timer::configure(config::Display::BACKLIGHT_LEDC_TIMER,      //
                                                clk_cfg,                                    //
                                                static_cast<ledc_timer_bit_t>(resolution),  //
                                                config::Display::BACKLIGHT_LEDC_FREQ,       //
                                                LEDC_LOW_SPEED_MODE);
  if (!timer_res) return timer_res.strip().log_error(TAG, "Failed to configure backlight timer");

  EspResult<Channel> chan_res = timer_res->add_channel(config::Display::BACKLIGHT_LEDC_CHANNEL,
                                                       config::Display::PIN_BACKLIGHT_PWM,
                                                       0);  // idle_level
  if (!chan_res) return chan_res.strip().log_error(TAG, "Failed to configure backlight channel");

  // Install the fade service globally. It returns ESP_ERR_INVALID_STATE if already installed by
  // another component, which is safe to ignore.
  esp_err_t fade_err = ledc_fade_func_install(0);
  if (fade_err != ESP_OK && fade_err != ESP_ERR_INVALID_STATE) {
    return EspError(fade_err).log(TAG, "Failed to install LEDC fade function");
  }

  timer_ = std::move(*timer_res);
  channel_ = std::move(*chan_res);

  ESP_LOGD(TAG, "Backlight initialized");
  return ESP_OK;
}

EspResult<> Backlight::reset() {
  if (channel_) {
    channel_.fade_stop();
  }
  ledc_fade_func_uninstall();
  level_ = 0;
  channel_.reset();
  return timer_.reset();
}

uint32_t Backlight::normalize_backlight_max_to_duty_max(uint8_t level, uint32_t duty_max) {
  if (level > config::Display::BACKLIGHT_MAX) {
    level = config::Display::BACKLIGHT_MAX;
  }
  float normalized = static_cast<float>(level) / static_cast<float>(config::Display::BACKLIGHT_MAX);
  // Gamma 2.2 Perception Correction
  // Maps linear UI percentages to logarithmic human eye sensitivity
  float gamma_corrected = std::powf(normalized, 2.2f);
  return static_cast<uint32_t>(gamma_corrected * static_cast<float>(duty_max) + 0.5f);
}

EspResult<> Backlight::set_level(uint8_t level, int fade_ms) {
  if (!channel_) {
    return config::Display::PIN_BACKLIGHT_PWM == GPIO_NUM_NC ? ESP_OK : ESP_ERR_INVALID_STATE;
  }
  if (level > config::Display::BACKLIGHT_MAX) {
    level = config::Display::BACKLIGHT_MAX;
  }

  ESP_LOGD(TAG, "Setting backlight to %d (fade_ms=%d)", level, fade_ms);
  level_ = level;

  // Calculate duty cycle
  uint32_t duty = normalize_backlight_max_to_duty_max(level, max_duty_);

  // Interrupt any fades currently in progress
  if (EspError err = channel_.fade_stop()) {
    return err.log(TAG, "Failed to stop active fade");
  }

  if (fade_ms > 0) {
    if (EspError err = channel_.set_fade_with_time(duty, fade_ms)) return err;
    return channel_.fade_start(LEDC_FADE_NO_WAIT);
  } else {
    if (EspError err = channel_.set_duty(duty)) return err;
    return channel_.update_duty();
  }
}

}  // namespace halpp::display