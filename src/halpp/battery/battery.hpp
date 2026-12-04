#pragma once

#include <array>
#include <cstdint>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_oneshot.h>

#include "espbase/esp_result.hpp"
#include "halpp/core/default_instance.hpp"

namespace halpp {

class Battery : public DefaultInstance<Battery> {
 public:
  struct Config {
    adc_unit_t unit = ADC_UNIT_1;
    adc_channel_t channel = ADC_CHANNEL_7;
    adc_atten_t atten = ADC_ATTEN_DB_12;
    float voltage_divider = 3.0f;
    float measurement_offset = 1.0f;
  };

  constexpr Battery() = default;
  explicit constexpr Battery(Config config) : config_(config), use_board_config_(false) {}
  ~Battery();

  Battery(const Battery&) = delete;
  Battery& operator=(const Battery&) = delete;
  Battery(Battery&& other) noexcept;
  Battery& operator=(Battery&& other) noexcept;

  EspResult<> init();
  EspResult<> reset();
  bool is_initialized() const { return adc_handle_ != nullptr; }

  EspResult<float> read_voltage();
  EspResult<uint8_t> read_level();

  static constexpr uint8_t voltage_to_level(float voltage) {
    struct CurvePoint {
      float voltage;
      uint8_t percentage;
    };
    // LiPo 1S discharge curve: voltage (V) -> state of charge (%)
    static constexpr std::array<CurvePoint, 21> kLipoCurve = {{
        {4.20f, 100}, {4.15f, 95}, {4.11f, 90}, {4.08f, 85}, {4.02f, 80}, {3.98f, 75},
        {3.95f, 70},  {3.91f, 65}, {3.87f, 60}, {3.85f, 55}, {3.84f, 50}, {3.82f, 45},
        {3.80f, 40},  {3.79f, 35}, {3.77f, 30}, {3.75f, 25}, {3.73f, 20}, {3.71f, 15},
        {3.69f, 10},  {3.61f, 5},  {3.27f, 0},
    }};

    if (voltage >= kLipoCurve.front().voltage) return 100;
    if (voltage <= kLipoCurve.back().voltage) return 0;

    for (size_t i = 0; i + 1 < kLipoCurve.size(); ++i) {
      if (voltage >= kLipoCurve[i + 1].voltage) {
        const float v_high = kLipoCurve[i].voltage;
        const float v_low = kLipoCurve[i + 1].voltage;
        const float p_high = static_cast<float>(kLipoCurve[i].percentage);
        const float p_low = static_cast<float>(kLipoCurve[i + 1].percentage);

        float pct = p_low + (voltage - v_low) * (p_high - p_low) / (v_high - v_low);
        if (pct > 100.0f) pct = 100.0f;
        if (pct < 0.0f) pct = 0.0f;
        return static_cast<uint8_t>(pct + 0.5f);
      }
    }
    return 0;
  }

 private:
  static bool init_calibration(adc_unit_t unit, adc_channel_t channel, adc_atten_t atten,
                               adc_cali_handle_t* out_handle);
  static EspResult<> deinit_calibration(adc_cali_handle_t handle);

  Config config_{};
  bool use_board_config_ = true;
  adc_oneshot_unit_handle_t adc_handle_ = nullptr;
  adc_cali_handle_t cali_handle_ = nullptr;
};

}  // namespace halpp
