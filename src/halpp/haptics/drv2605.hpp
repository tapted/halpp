#pragma once

#include <cstdint>
#include <span>
#include <soc/gpio_num.h>

#include "espbase/esp_result.hpp"
#include "halpp/config.hpp"
#include "halpp/core/default_instance.hpp"
#include "halpp/i2c/i2c_device.hpp"

namespace halpp::haptics {

/**
 * @brief Zero-allocation I2C driver for the TI DRV2605 / DRV2605L haptic motor driver.
 *
 * Supports both LRA (Linear Resonant Actuator, Library 6, closed-loop auto-resonance) and ERM
 * (Eccentric Rotating Mass, Libraries 1-5/7) actuators, ROM waveform playback & multi-slot
 * sequences, Real-Time Playback (RTP), closed-loop auto-calibration, and I2C standby for low-power
 * sleep (essential on boards where EN is hardwired to 3V3).
 */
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

  // Common TI Immersion TS2200 ROM waveform IDs (1..123; 0 terminates a sequence).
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
    None,             // Keep DRV2605 power-on defaults (no auto-calibration, no NVS access)
    LoadOrCalibrate,  // Load cached calibration from NVS; run auto-cal and save if missing/stale
    ForceCalibrate,   // Always run auto-calibration on init() and save the result to NVS
  };

  // Persisted closed-loop calibration parameters (TI DRV2605L regs 0x18, 0x19, 0x1A[1:0]).
  struct CalibrationData {
    uint8_t comp = 0;       // AUTOCAL_COMP (0x18)
    uint8_t bemf = 0;       // AUTOCAL_BEMF (0x19)
    uint8_t bemf_gain = 0;  // FEEDBACK_CONTROL[1:0] (0..3)
    uint8_t valid = 0;      // 1 = populated by a passing auto_calibrate()
    uint8_t is_lra = 0;
    uint8_t rated_voltage = 0;
    uint8_t overdrive_clamp = 0;
  };

  // Encodes a sequence wait slot (units * 10 ms, up to 1270 ms) for play_sequence().
  static constexpr uint8_t wait_10ms(uint8_t units) {
    return static_cast<uint8_t>(0x80u | (units & 0x7Fu));
  }

  struct Config {
    uint8_t i2c_address = halpp::config::Haptics::I2C_ADDRESS;
    uint32_t i2c_freq_hz = halpp::config::Haptics::I2C_FREQ_HZ;
    bool is_lra = halpp::config::Haptics::IS_LRA;
    gpio_num_t enable_pin = halpp::config::Haptics::PIN_ENABLE;
    CalibrationMode calibration = CalibrationMode::LoadOrCalibrate;
    uint8_t rated_voltage = 0;    // 0 = keep chip default (0x3E)
    uint8_t overdrive_clamp = 0;  // 0 = keep chip default (0x8C)
  };

  constexpr Drv2605() = default;
  explicit constexpr Drv2605(Config config) : config_(config) {}
  explicit Drv2605(I2CDevice device) : i2c_dev_(std::move(device)) {}
  Drv2605(I2CDevice device, Config config) : config_(config), i2c_dev_(std::move(device)) {}
  ~Drv2605();

  Drv2605(const Drv2605&) = delete;
  Drv2605& operator=(const Drv2605&) = delete;
  Drv2605(Drv2605&&) = delete;
  Drv2605& operator=(Drv2605&&) = delete;

  EspResult<> init();
  EspResult<> reset();
  bool is_initialized() const { return initialized_; }

  // Plays a single ROM waveform effect (writes WAVESEQ1..2 and triggers GO).
  EspResult<> play(Effect effect) { return play_id(static_cast<uint8_t>(effect)); }
  EspResult<> play_id(uint8_t waveform_id);

  // Best-effort helper: plays `effect` on the default instance if initialized, no-op otherwise.
  static void try_play(Effect effect) {
    if (has_default_instance()) {
      (void)default_instance().play(effect);
    }
  }

  // Plays up to 8 waveform / wait_10ms() slots and triggers GO.
  EspResult<> play_sequence(std::span<const uint8_t> slots);

  // Stops any active waveform playback (clears GO).
  EspResult<> stop();
  EspResult<bool> is_playing();

  EspResult<> set_library(Library lib);
  EspResult<> set_mode(Mode mode);
  EspResult<> set_standby(bool standby);
  bool is_standby() const { return standby_; }

  // Sets the Real-Time Playback signed amplitude (-127..+127, matching default signed RTP format;
  // effective in Mode::RealTimePlayback).
  EspResult<> set_realtime_value(int8_t value);

  // Runs closed-loop auto-calibration for the configured ERM/LRA actuator.
  EspResult<> auto_calibrate(uint32_t timeout_ms = 1500);

  // Reads or applies the closed-loop calibration registers (COMP, BEMF, BEMF_GAIN).
  EspResult<CalibrationData> read_calibration();
  EspResult<> apply_calibration(const CalibrationData& cal);

  EspResult<uint8_t> read_status();
  uint8_t device_id() const { return device_id_; }
  const Config& config() const { return config_; }

 private:
  const Config config_{};
  I2CDevice i2c_dev_;
  Mode mode_ = Mode::InternalTrigger;
  bool standby_ = false;
  bool initialized_ = false;
  uint8_t device_id_ = 0;
  uint8_t cached_single_effect_ = 0;
};

}  // namespace halpp::haptics
