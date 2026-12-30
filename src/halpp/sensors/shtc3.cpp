#include "halpp/sensors/shtc3.hpp"

#include <algorithm>
#include <array>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "halpp/i2c/i2c_master.hpp"

static constexpr char TAG[] = "halpp::Shtc3";

namespace halpp::sensors {
namespace {

constexpr uint16_t kCmdSleep = 0xB098;
constexpr uint16_t kCmdWakeup = 0x3517;
constexpr uint16_t kCmdSoftReset = 0x805D;
constexpr uint16_t kCmdReadId = 0xEFC8;
// Clock-stretching disabled, temperature first:
constexpr uint16_t kCmdMeasNormal = 0x7866;    // max 12.1 ms
constexpr uint16_t kCmdMeasLowPower = 0x609C;  // max 0.8 ms

constexpr uint16_t kIdMask = 0x083F;
constexpr uint16_t kIdExpected = 0x0807;

// Compile-time check against Sensirion SHTC3 datasheet CRC example: CRC(0xBEEF) == 0x92.
constexpr uint8_t kCrcTestVec[2] = {0xBE, 0xEF};
static_assert(Shtc3::crc8(kCrcTestVec, 2) == 0x92);

struct ScopedSleep {
  Shtc3* self;
  EspResult<> (Shtc3::*sleep_fn)();
  ~ScopedSleep() {
    if (self) {
      (self->*sleep_fn)().log_error(TAG, "Failed to put SHTC3 back to sleep");
    }
  }
};

}  // namespace

EspResult<> Shtc3::send_cmd(uint16_t cmd) {
  const std::array<uint8_t, 2> buf = {
      static_cast<uint8_t>(cmd >> 8),
      static_cast<uint8_t>(cmd & 0xFF),
  };
  return i2c_dev_.tx(buf);
}

EspResult<> Shtc3::wake() {
  if (EspError err = send_cmd(kCmdWakeup)) return err;
  // Datasheet t_PU max = 240 us.
  esp_rom_delay_us(250);
  return ESP_OK;
}

EspResult<> Shtc3::sleep() {
  return send_cmd(kCmdSleep);
}

EspResult<uint16_t> Shtc3::read_id() {
  const std::array<uint8_t, 2> cmd = {
      static_cast<uint8_t>(kCmdReadId >> 8),
      static_cast<uint8_t>(kCmdReadId & 0xFF),
  };
  std::array<uint8_t, 3> rx = {};
  if (EspError err = i2c_dev_.txrx(cmd, rx)) return err;
  if (crc8(rx.data(), 2) != rx[2]) {
    ESP_LOGE(TAG, "ID CRC mismatch (got 0x%02x, expected 0x%02x)", rx[2], crc8(rx.data(), 2));
    return ESP_ERR_INVALID_CRC;
  }
  return static_cast<uint16_t>((rx[0] << 8) | rx[1]);
}

EspResult<> Shtc3::init() {
  if (is_initialized()) return ESP_OK;

  auto dev = I2CMaster::instance().add_device(config_.i2c_address, config_.i2c_freq_hz);
  if (!dev) return dev.strip().log_error(TAG, "Failed to add SHTC3 I2C device");
  i2c_dev_ = std::move(*dev);

  if (EspError err = wake()) {
    reset();
    return err.log(TAG, "Failed to wake SHTC3");
  }

  // Always put SHTC3 back into 0.3 uA sleep when leaving init().
  ScopedSleep sleep_guard{this, &Shtc3::sleep};

  auto id = read_id();
  if (!id) {
    sleep_guard.self = nullptr;
    reset();
    return id.strip().log_error(TAG, "Failed to read SHTC3 ID");
  }
  if ((*id & kIdMask) != kIdExpected) {
    ESP_LOGE(TAG, "Unexpected SHTC3 ID: 0x%04x (masked 0x%04x != 0x%04x)", *id, *id & kIdMask,
             kIdExpected);
    sleep_guard.self = nullptr;
    reset();
    return ESP_ERR_INVALID_RESPONSE;
  }

  device_id_ = *id;
  ESP_LOGI(TAG, "SHTC3 initialized (ID=0x%04x, offset=%.2f C)", device_id_, config_.temp_offset_c);
  return ESP_OK;
}

EspResult<> Shtc3::reset() {
  device_id_ = 0;
  return i2c_dev_.reset();
}

EspResult<> Shtc3::soft_reset() {
  if (!is_initialized()) return ESP_ERR_INVALID_STATE;
  if (EspError err = wake()) return err;
  ScopedSleep sleep_guard{this, &Shtc3::sleep};
  if (EspError err = send_cmd(kCmdSoftReset)) return err;
  esp_rom_delay_us(250);
  return ESP_OK;
}

EspResult<Shtc3Reading> Shtc3::read(Shtc3Mode mode) {
  if (!is_initialized()) return ESP_ERR_INVALID_STATE;

  if (EspError err = wake()) return err.log(TAG, "Wake failed");
  ScopedSleep sleep_guard{this, &Shtc3::sleep};

  const uint16_t meas_cmd = (mode == Shtc3Mode::Normal) ? kCmdMeasNormal : kCmdMeasLowPower;
  if (EspError err = send_cmd(meas_cmd)) return err.log(TAG, "Measurement command failed");

  // Datasheet t_MEAS max: 12.1 ms (normal) / 0.8 ms (low power).
  // Add +1 tick to pdMS_TO_TICKS() so 100 Hz tick rates never round below t_MEAS.
  if (mode == Shtc3Mode::Normal) {
    vTaskDelay(pdMS_TO_TICKS(20) + 1);
  } else {
    esp_rom_delay_us(1500);
  }

  std::array<uint8_t, 6> rx = {};
  if (EspError err = i2c_dev_.rx(rx)) return err.log(TAG, "Measurement read failed");

  if (crc8(rx.data(), 2) != rx[2]) {
    ESP_LOGE(TAG, "Temperature CRC mismatch");
    return ESP_ERR_INVALID_CRC;
  }
  if (crc8(rx.data() + 3, 2) != rx[5]) {
    ESP_LOGE(TAG, "Humidity CRC mismatch");
    return ESP_ERR_INVALID_CRC;
  }

  const uint16_t raw_t = static_cast<uint16_t>((rx[0] << 8) | rx[1]);
  const uint16_t raw_rh = static_cast<uint16_t>((rx[3] << 8) | rx[4]);

  Shtc3Reading reading;
  reading.temperature_c = -45.0f + 175.0f * (static_cast<float>(raw_t) / 65536.0f) +
                          config_.temp_offset_c;
  reading.humidity_pct =
      std::clamp(100.0f * (static_cast<float>(raw_rh) / 65536.0f), 0.0f, 100.0f);
  return reading;
}

}  // namespace halpp::sensors
