#pragma once

#include <cstdint>

#include "espbase/esp_result.hpp"
#include "halpp/config.hpp"
#include "halpp/core/default_instance.hpp"
#include "halpp/i2c/i2c_device.hpp"

namespace halpp::sensors {

struct Shtc3Reading {
  float temperature_c = 0.0f;
  float humidity_pct = 0.0f;
};

enum class Shtc3Mode : uint8_t {
  Normal,    // High repeatability (~12.1 ms max measurement time)
  LowPower,  // Fast/low-power measurement (~0.8 ms max measurement time)
};

/**
 * @brief Sensirion SHTC3 I2C temperature & humidity sensor driver.
 *
 * Designed for ultra-low-power duty cycles: automatically wakes the sensor before each
 * measurement, verifies both CRC-8 checksums (poly 0x31, init 0xFF), and returns the
 * chip to sleep mode (0.3 uA typical vs. 45 uA idle) before returning.
 */
class Shtc3 : public DefaultInstance<Shtc3> {
 public:
  struct Config {
    uint8_t i2c_address = halpp::config::Sensors::SHTC3_I2C_ADDRESS;
    uint32_t i2c_freq_hz = 400000;
    float temp_offset_c = halpp::config::Sensors::SHTC3_TEMP_OFFSET_C;
  };

  constexpr Shtc3() = default;
  explicit constexpr Shtc3(Config config) : config_(config) {}
  ~Shtc3() { reset(); }

  Shtc3(const Shtc3&) = delete;
  Shtc3& operator=(const Shtc3&) = delete;
  Shtc3(Shtc3&&) = delete;
  Shtc3& operator=(Shtc3&&) = delete;

  EspResult<> init();
  EspResult<> reset();
  bool is_initialized() const { return static_cast<bool>(i2c_dev_); }

  /** @brief Wake sensor, perform measurement, validate CRC-8, and return sensor to sleep. */
  EspResult<Shtc3Reading> read(Shtc3Mode mode = Shtc3Mode::Normal);

  /** @brief Issue SHTC3 soft reset (0x805D) and put sensor back to sleep. */
  EspResult<> soft_reset();

  /** @brief Cached 16-bit sensor ID read during init() (valid mask: (id & 0x083F) == 0x0807). */
  uint16_t device_id() const { return device_id_; }

  static constexpr uint8_t crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0xFF;
    for (size_t i = 0; i < len; ++i) {
      crc ^= data[i];
      for (int bit = 0; bit < 8; ++bit) {
        crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x31)
                           : static_cast<uint8_t>(crc << 1);
      }
    }
    return crc;
  }

 private:
  EspResult<> send_cmd(uint16_t cmd);
  EspResult<> wake();
  EspResult<> sleep();
  EspResult<uint16_t> read_id();

  const Config config_{};
  I2CDevice i2c_dev_;
  uint16_t device_id_ = 0;
};

}  // namespace halpp::sensors
