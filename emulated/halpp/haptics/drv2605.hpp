#pragma once

#include <cstdint>
#include <span>

#include "espbase/esp_result.hpp"
#include "halpp/config.hpp"
#include "halpp/core/default_instance.hpp"

namespace halpp::haptics {

// Host / desktop emulation shim for Drv2605.
// Matches the hardware API so shared application code stays free of #if LV_USE_SDL guards.
class Drv2605 : public DefaultInstance<Drv2605> {
 public:
  static constexpr uint8_t I2C_ADDRESS_DEFAULT = 0x5A;
  static constexpr size_t MAX_SEQUENCE_SLOTS = 8;

  enum class Mode : uint8_t {
    InternalTrigger = 0,
    ExternalEdgeTrigger = 1,
    ExternalLevelTrigger = 2,
    PwmAnalog = 3,
    AudioToVibe = 4,
    RealTimePlayback = 5,
    Diagnostics = 6,
    AutoCalibration = 7,
  };

  enum class Library : uint8_t {
    Empty = 0,
    ErmA = 1,
    ErmB = 2,
    ErmC = 3,
    ErmD = 4,
    ErmE = 5,
    Lra = 6,
    ErmF = 7,
  };

  enum class Effect : uint8_t {
    None = 0,
    StrongClick100 = 1,
    StrongClick60 = 2,
    StrongClick30 = 3,
    SharpClick100 = 4,
    SharpClick60 = 5,
    SharpClick30 = 6,
    SoftBump100 = 7,
    SoftBump60 = 8,
    SoftBump30 = 9,
    DoubleClick100 = 10,
    DoubleClick60 = 11,
    TripleClick100 = 12,
    SoftFuzz60 = 13,
    StrongBuzz100 = 14,
    Alert750ms = 15,
    Alert1000ms = 16,
    StrongClick1 = 17,
    MediumClick1 = 21,
    SharpTick1 = 24,
    SharpTick2 = 25,
    SharpTick3 = 26,
    ShortDoubleClickStrong1 = 27,
    ShortDoubleClickMedium1 = 31,
    ShortDoubleSharpTick1 = 34,
    Buzz1 = 47,
    Buzz2 = 48,
    Buzz3 = 49,
    Buzz4 = 50,
    Buzz5 = 51,
    PulsingStrong1 = 52,
    PulsingMedium1 = 54,
    PulsingSharp1 = 56,
    TransitionClick1 = 58,
    TransitionHum1 = 64,
    SmoothHum1 = 94,
  };

  enum class CalibrationMode : uint8_t {
    None,
    LoadOrCalibrate,
    ForceCalibrate,
  };

  struct CalibrationData {
    uint8_t comp = 0;
    uint8_t bemf = 0;
    uint8_t bemf_gain = 0;
    uint8_t valid = 0;
    uint8_t is_lra = 0;
    uint8_t rated_voltage = 0;
    uint8_t overdrive_clamp = 0;
  };

  static constexpr uint8_t wait_10ms(uint8_t units) {
    return static_cast<uint8_t>(0x80u | (units & 0x7Fu));
  }

  struct Config {
    uint8_t i2c_address = halpp::config::Haptics::I2C_ADDRESS;
    bool is_lra = halpp::config::Haptics::IS_LRA;
    CalibrationMode calibration = CalibrationMode::LoadOrCalibrate;
    uint8_t rated_voltage = 0;
    uint8_t overdrive_clamp = 0;
  };

  constexpr Drv2605() = default;
  explicit constexpr Drv2605(Config config) : config_(config) {}
  ~Drv2605() { reset(); }

  Drv2605(const Drv2605&) = delete;
  Drv2605& operator=(const Drv2605&) = delete;
  Drv2605(Drv2605&&) = delete;
  Drv2605& operator=(Drv2605&&) = delete;

  EspResult<> init() {
    initialized_ = true;
    standby_ = false;
    return ESP_OK;
  }

  EspResult<> reset() {
    initialized_ = false;
    standby_ = false;
    return ESP_OK;
  }

  bool is_initialized() const { return initialized_; }

  EspResult<> play(Effect effect) { return play_id(static_cast<uint8_t>(effect)); }
  static void try_play(Effect effect) {
    if (has_default_instance()) {
      (void)default_instance().play(effect);
    }
  }
  EspResult<> play_id(uint8_t waveform_id) {
    if (!initialized_) return ESP_ERR_INVALID_STATE;
    standby_ = false;
    last_effect_id_ = waveform_id;
    ++play_count_;
    return ESP_OK;
  }

  EspResult<> play_sequence(std::span<const uint8_t> slots) {
    if (!initialized_) return ESP_ERR_INVALID_STATE;
    if (slots.empty() || slots.size() > MAX_SEQUENCE_SLOTS) return ESP_ERR_INVALID_ARG;
    standby_ = false;
    last_effect_id_ = slots[0];
    ++play_count_;
    return ESP_OK;
  }

  EspResult<> stop() { return initialized_ ? ESP_OK : ESP_ERR_INVALID_STATE; }
  EspResult<bool> is_playing() {
    if (!initialized_) return EspError(ESP_ERR_INVALID_STATE);
    return false;
  }

  EspResult<> set_library(Library) { return ESP_OK; }
  EspResult<> set_mode(Mode mode) {
    mode_ = mode;
    return ESP_OK;
  }
  EspResult<> set_standby(bool standby) {
    standby_ = standby;
    return ESP_OK;
  }
  bool is_standby() const { return standby_; }
  EspResult<> set_realtime_value(int8_t) { return initialized_ ? ESP_OK : ESP_ERR_INVALID_STATE; }
  EspResult<> auto_calibrate(uint32_t = 1500) {
    return initialized_ ? ESP_OK : ESP_ERR_INVALID_STATE;
  }
  EspResult<CalibrationData> read_calibration() {
    if (!initialized_) return EspError(ESP_ERR_INVALID_STATE);
    return cal_;
  }
  EspResult<> apply_calibration(const CalibrationData& cal) {
    if (!initialized_) return ESP_ERR_INVALID_STATE;
    cal_ = cal;
    return ESP_OK;
  }
  EspResult<uint8_t> read_status() { return uint8_t{0xE0}; }
  uint8_t device_id() const { return 7; }
  const Config& config() const { return config_; }

  // Test helpers
  uint8_t last_effect_id() const { return last_effect_id_; }
  uint32_t play_count() const { return play_count_; }

 private:
  const Config config_{};
  Mode mode_ = Mode::InternalTrigger;
  bool standby_ = false;
  bool initialized_ = false;
  uint8_t last_effect_id_ = 0;
  uint32_t play_count_ = 0;
  CalibrationData cal_{};
};

}  // namespace halpp::haptics
