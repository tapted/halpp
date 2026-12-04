#pragma once

#include <cstdint>

#include "espbase/esp_result.hpp"
#include "halpp/core/default_instance.hpp"

namespace halpp {

class Battery : public DefaultInstance<Battery> {
 public:
  constexpr Battery() = default;
  ~Battery() = default;

  EspResult<> init() { return ESP_OK; }
  EspResult<> reset() { return ESP_OK; }
  bool is_initialized() const { return true; }

  EspResult<float> read_voltage() { return 4.2f; }
  EspResult<uint8_t> read_level() { return uint8_t{100}; }
  static constexpr uint8_t voltage_to_level(float /*voltage*/) { return 100; }
};

}  // namespace halpp
