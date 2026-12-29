/**
 * @file led_strip.hpp
 * @brief RAII wrapper for ESP-IDF LED Strip Driver
 */

#pragma once

#include <cstdint>
#include <led_strip_types.h>
#include <soc/gpio_num.h>

#include "espbase/esp_result.hpp"
#include "halpp/core/default_instance.hpp"

namespace halpp {

// Configuration struct with defaults optimized for WS2812
struct RmtConfig {
  gpio_num_t gpio_num;
  uint32_t max_leds = 1;
  led_model_t model = LED_MODEL_WS2812;
  led_color_component_format_t color_fmt = LED_STRIP_COLOR_COMPONENT_FMT_GRB;
  uint32_t resolution_hz = 10 * 1000 * 1000;  // 10MHz resolution default
  bool with_dma = false;
  bool auto_refresh = max_leds == 1;
};

class LedStrip : public DefaultInstance<LedStrip> {
 public:
  constexpr LedStrip() = default;
  ~LedStrip() { reset(); }

  static EspResult<LedStrip> create_rmt(const RmtConfig& config);
  static EspResult<> init_default(const RmtConfig& config);

  LedStrip(LedStrip&& other) noexcept;
  LedStrip& operator=(LedStrip&& other) noexcept;

  explicit operator bool() const { return handle_ != nullptr; }
  bool operator!() const { return handle_ == nullptr; }

  EspResult<> reset();

  // --- Pixel Operations ---
  EspResult<> set_pixel(uint32_t index, uint32_t r, uint32_t g, uint32_t b);
  EspResult<> set_pixel_rgbw(uint32_t index, uint32_t r, uint32_t g, uint32_t b, uint32_t w);
  EspResult<> set_pixel_hsv(uint32_t index, uint16_t hue, uint8_t sat, uint8_t val);
  EspResult<> set_pixel_hsv_16(uint32_t index, uint16_t hue, uint16_t sat, uint16_t val);

  EspResult<> refresh();
  EspResult<> clear();

  uint32_t max_leds() const { return max_leds_; }
  bool has_white() const { return has_white_; }

 private:
  led_strip_handle_t handle_ = nullptr;
  uint32_t max_leds_ = 0;
  bool has_white_ = false;
  bool auto_refresh_ = false;

  explicit LedStrip(led_strip_handle_t handle, uint32_t max_leds, bool has_white, bool auto_refresh)
      : handle_(handle), max_leds_(max_leds), has_white_(has_white), auto_refresh_(auto_refresh) {}

  template <typename Func>
  EspResult<> helper(Func func);
};

}  // namespace halpp