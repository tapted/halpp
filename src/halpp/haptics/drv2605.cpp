#include "halpp/haptics/drv2605.hpp"

#include <algorithm>
#include <array>
#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "halpp/i2c/i2c_master.hpp"

namespace halpp::haptics {

namespace {

constexpr char TAG[] = "Drv2605";

// TI DRV2605 / DRV2605L Register Map
constexpr uint8_t REG_STATUS = 0x00;
constexpr uint8_t REG_MODE = 0x01;
constexpr uint8_t REG_RTP_INPUT = 0x02;
constexpr uint8_t REG_LIBRARY_SEL = 0x03;
constexpr uint8_t REG_WAVESEQ1 = 0x04;
constexpr uint8_t REG_GO = 0x0C;
constexpr uint8_t REG_OVERDRIVE_TIME = 0x0D;
constexpr uint8_t REG_SUSTAIN_POS = 0x0E;
constexpr uint8_t REG_SUSTAIN_NEG = 0x0F;
constexpr uint8_t REG_BRAKE_TIME = 0x10;
constexpr uint8_t REG_AUDIO_CTRL = 0x11;
constexpr uint8_t REG_RATED_VOLTAGE = 0x16;
constexpr uint8_t REG_OD_CLAMP = 0x17;
constexpr uint8_t REG_AUTOCAL_COMP = 0x18;
constexpr uint8_t REG_AUTOCAL_BEMF = 0x19;
constexpr uint8_t REG_FEEDBACK_CTRL = 0x1A;
constexpr uint8_t REG_CONTROL3 = 0x1D;

// Bit masks
constexpr uint8_t STATUS_DIAG_RESULT = 1u << 3;
constexpr uint8_t MODE_STANDBY = 1u << 6;
constexpr uint8_t FEEDBACK_N_ERM_LRA = 1u << 7;
constexpr uint8_t CONTROL3_LRA_OPEN_LOOP = 1u << 0;

}  // namespace

Drv2605::~Drv2605() {
  reset();
}

EspResult<> Drv2605::init() {
  if (initialized_) return ESP_OK;

  if (config_.enable_pin != GPIO_NUM_NC) {
    if (EspError err = gpio_set_direction(config_.enable_pin, GPIO_MODE_OUTPUT)) {
      return err.log(TAG, "Failed to configure enable GPIO");
    }
    if (EspError err = gpio_set_level(config_.enable_pin, 1)) {
      return err.log(TAG, "Failed to assert enable GPIO");
    }
    // Datasheet t_startup: >= 250 us from EN high before I2C transactions.
    esp_rom_delay_us(500);
  }

  if (!i2c_dev_) {
    if (EspError err = EspError::check(
            I2CMaster::instance().add_device(config_.i2c_address, config_.i2c_freq_hz),
            &i2c_dev_)) {
      return err.log(TAG, "Failed to add DRV2605 I2C device");
    }
  }

  uint8_t status = 0;
  if (EspError err = EspError::check(i2c_dev_.read_reg(REG_STATUS), &status)) {
    return err.log(TAG, "Failed to read STATUS register");
  }
  device_id_ = (status >> 5) & 0x07u;

  // Exit standby and select Internal Trigger mode (GO register).
  mode_ = Mode::InternalTrigger;
  standby_ = false;
  if (EspError err = i2c_dev_.write_reg(REG_MODE, static_cast<uint8_t>(mode_))) {
    return err.log(TAG, "Failed to exit standby");
  }
  esp_rom_delay_us(300);

  // Clear RTP and timing offsets so ROM waveforms play unmodified.
  if (EspError err = i2c_dev_.write_reg(REG_RTP_INPUT, 0x00)) return err;
  const uint8_t zero_offsets[5] = {0, 0, 0, 0, 0};
  if (EspError err = i2c_dev_.write_reg(REG_OVERDRIVE_TIME, zero_offsets)) return err;

  // Configure ERM vs. LRA feedback and default ROM library.
  uint8_t feedback = 0;
  if (EspError err = EspError::check(i2c_dev_.read_reg(REG_FEEDBACK_CTRL), &feedback)) {
    return err.log(TAG, "Failed to read FEEDBACK_CONTROL");
  }
  if (config_.is_lra) {
    feedback |= FEEDBACK_N_ERM_LRA;
  } else {
    feedback &= static_cast<uint8_t>(~FEEDBACK_N_ERM_LRA);
  }
  if (EspError err = i2c_dev_.write_reg(REG_FEEDBACK_CTRL, feedback)) {
    return err.log(TAG, "Failed to write FEEDBACK_CONTROL");
  }

  if (config_.is_lra) {
    // Ensure closed-loop auto-resonance for LRA actuators.
    uint8_t ctrl3 = 0;
    if (EspError err = EspError::check(i2c_dev_.read_reg(REG_CONTROL3), &ctrl3)) return err;
    ctrl3 &= static_cast<uint8_t>(~CONTROL3_LRA_OPEN_LOOP);
    if (EspError err = i2c_dev_.write_reg(REG_CONTROL3, ctrl3)) return err;
  }

  if (config_.rated_voltage != 0) {
    if (EspError err = i2c_dev_.write_reg(REG_RATED_VOLTAGE, config_.rated_voltage)) return err;
  }
  if (config_.overdrive_clamp != 0) {
    if (EspError err = i2c_dev_.write_reg(REG_OD_CLAMP, config_.overdrive_clamp)) return err;
  }

  if (EspError err = set_library(config_.is_lra ? Library::Lra : Library::ErmA)) {
    return err.log(TAG, "Failed to select waveform library");
  }

  initialized_ = true;

  if (config_.auto_calibrate) {
    if (EspError err = auto_calibrate()) {
      err.log(TAG, "Auto-calibration failed (continuing with default calibration)");
    }
  }

  ESP_LOGI(TAG, "Initialized (addr=0x%02X, dev_id=%u, actuator=%s, lib=%u)", config_.i2c_address,
           static_cast<unsigned>(device_id_), config_.is_lra ? "LRA" : "ERM",
           static_cast<unsigned>(config_.is_lra ? Library::Lra : Library::ErmA));
  return ESP_OK;
}

EspResult<> Drv2605::reset() {
  EspResult<> ret = ESP_OK;
  if (i2c_dev_ && initialized_) {
    ret = set_standby(true);
  }
  if (config_.enable_pin != GPIO_NUM_NC) {
    gpio_set_level(config_.enable_pin, 0);
  }
  i2c_dev_.reset();
  initialized_ = false;
  standby_ = false;
  return ret;
}

EspResult<> Drv2605::play_id(uint8_t waveform_id) {
  if (!initialized_) return ESP_ERR_INVALID_STATE;
  if (standby_) {
    if (EspError err = set_standby(false)) return err;
  }
  const uint8_t seq[2] = {waveform_id, 0x00};
  if (EspError err = i2c_dev_.write_reg(REG_WAVESEQ1, seq)) return err;
  return i2c_dev_.write_reg(REG_GO, 0x01);
}

EspResult<> Drv2605::play_sequence(std::span<const uint8_t> slots) {
  if (!initialized_) return ESP_ERR_INVALID_STATE;
  if (slots.empty() || slots.size() > MAX_SEQUENCE_SLOTS) return ESP_ERR_INVALID_ARG;
  if (standby_) {
    if (EspError err = set_standby(false)) return err;
  }

  std::array<uint8_t, MAX_SEQUENCE_SLOTS + 1> buf{};
  buf[0] = REG_WAVESEQ1;
  const size_t count = slots.size();
  std::copy_n(slots.data(), count, buf.data() + 1);
  // Zero-terminate if fewer than 8 slots were supplied.
  const size_t tx_len = (count < MAX_SEQUENCE_SLOTS) ? (count + 2) : (MAX_SEQUENCE_SLOTS + 1);
  if (EspError err = i2c_dev_.tx(std::span<const uint8_t>(buf.data(), tx_len))) return err;
  return i2c_dev_.write_reg(REG_GO, 0x01);
}

EspResult<> Drv2605::stop() {
  if (!initialized_) return ESP_ERR_INVALID_STATE;
  return i2c_dev_.write_reg(REG_GO, 0x00);
}

EspResult<bool> Drv2605::is_playing() {
  if (!initialized_) return EspError(ESP_ERR_INVALID_STATE);
  uint8_t go = 0;
  if (EspError err = EspError::check(i2c_dev_.read_reg(REG_GO), &go)) return err;
  return (go & 0x01u) != 0;
}

EspResult<> Drv2605::set_library(Library lib) {
  if (!i2c_dev_) return ESP_ERR_INVALID_STATE;
  return i2c_dev_.write_reg(REG_LIBRARY_SEL, static_cast<uint8_t>(lib));
}

EspResult<> Drv2605::set_mode(Mode mode) {
  if (!i2c_dev_) return ESP_ERR_INVALID_STATE;
  const uint8_t val =
      static_cast<uint8_t>(mode) | (standby_ ? MODE_STANDBY : static_cast<uint8_t>(0));
  if (EspError err = i2c_dev_.write_reg(REG_MODE, val)) return err;
  mode_ = mode;
  return ESP_OK;
}

EspResult<> Drv2605::set_standby(bool standby) {
  if (!i2c_dev_) return ESP_ERR_INVALID_STATE;
  const uint8_t val =
      static_cast<uint8_t>(mode_) | (standby ? MODE_STANDBY : static_cast<uint8_t>(0));
  if (EspError err = i2c_dev_.write_reg(REG_MODE, val)) return err;
  const bool was_standby = standby_;
  standby_ = standby;
  if (was_standby && !standby) {
    // Allow oscillator/regulator startup (~250 us per datasheet) before GO.
    esp_rom_delay_us(300);
  }
  return ESP_OK;
}

EspResult<> Drv2605::set_realtime_value(uint8_t value) {
  if (!initialized_) return ESP_ERR_INVALID_STATE;
  return i2c_dev_.write_reg(REG_RTP_INPUT, value);
}

EspResult<> Drv2605::auto_calibrate(uint32_t timeout_ms) {
  if (!initialized_) return ESP_ERR_INVALID_STATE;
  if (standby_) {
    if (EspError err = set_standby(false)) return err;
  }

  const Mode prev_mode = mode_;
  if (EspError err = set_mode(Mode::AutoCalibration)) return err;
  if (EspError err = i2c_dev_.write_reg(REG_GO, 0x01)) {
    set_mode(prev_mode);
    return err;
  }

  const TickType_t start = xTaskGetTickCount();
  const TickType_t budget = pdMS_TO_TICKS(timeout_ms);
  bool done = false;
  while (true) {
    uint8_t go = 0;
    if (EspError err = EspError::check(i2c_dev_.read_reg(REG_GO), &go)) {
      set_mode(prev_mode);
      return err;
    }
    if ((go & 0x01u) == 0) {
      done = true;
      break;
    }
    if ((xTaskGetTickCount() - start) >= budget) break;
    vTaskDelay(pdMS_TO_TICKS(10));
  }

  set_mode(prev_mode);
  if (!done) {
    return EspError(ESP_ERR_TIMEOUT).log(TAG, "Auto-calibration timed out");
  }

  uint8_t status = 0;
  if (EspError err = EspError::check(i2c_dev_.read_reg(REG_STATUS), &status)) return err;
  if ((status & STATUS_DIAG_RESULT) != 0) {
    return EspError(ESP_FAIL).log(TAG, "Auto-calibration reported DIAG_RESULT failure");
  }

  uint8_t comp = 0;
  uint8_t bemf = 0;
  if (auto r = i2c_dev_.read_reg(REG_AUTOCAL_COMP)) comp = *r;
  if (auto r = i2c_dev_.read_reg(REG_AUTOCAL_BEMF)) bemf = *r;
  ESP_LOGI(TAG, "Auto-calibration complete (COMP=0x%02X, BEMF=0x%02X)", comp, bemf);
  return ESP_OK;
}

EspResult<uint8_t> Drv2605::read_status() {
  if (!i2c_dev_) return EspError(ESP_ERR_INVALID_STATE);
  return i2c_dev_.read_reg(REG_STATUS);
}

}  // namespace halpp::haptics
