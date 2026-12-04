#include "halpp/battery/battery.hpp"

#include <esp_log.h>
#include <utility>

#include "halpp/config.hpp"

static constexpr char TAG[] = "halpp::Battery";

namespace halpp {

Battery::~Battery() {
  reset().log_error(TAG, "Failed to reset Battery in destructor");
}

Battery::Battery(Battery&& other) noexcept
    : config_(other.config_),
      use_board_config_(other.use_board_config_),
      adc_handle_(std::exchange(other.adc_handle_, nullptr)),
      cali_handle_(std::exchange(other.cali_handle_, nullptr)) {}

Battery& Battery::operator=(Battery&& other) noexcept {
  if (this != &other) {
    reset().log_error(TAG, "Failed to reset Battery on move assign");
    config_ = other.config_;
    use_board_config_ = other.use_board_config_;
    adc_handle_ = std::exchange(other.adc_handle_, nullptr);
    cali_handle_ = std::exchange(other.cali_handle_, nullptr);
  }
  return *this;
}

bool Battery::init_calibration(adc_unit_t unit, adc_channel_t channel, adc_atten_t atten,
                               adc_cali_handle_t* out_handle) {
  adc_cali_handle_t handle = nullptr;
  esp_err_t ret = ESP_ERR_NOT_SUPPORTED;
  bool calibrated = false;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
  if (!calibrated) {
    ESP_LOGD(TAG, "Calibration scheme: Curve Fitting");
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = unit,
        .chan = channel,
        .atten = atten,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_cali_create_scheme_curve_fitting(&cali_config, &handle);
    if (ret == ESP_OK) calibrated = true;
  }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
  if (!calibrated) {
    ESP_LOGD(TAG, "Calibration scheme: Line Fitting");
    adc_cali_line_fitting_config_t cali_config = {
        .unit_id = unit,
        .atten = atten,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_cali_create_scheme_line_fitting(&cali_config, &handle);
    if (ret == ESP_OK) calibrated = true;
  }
#endif

  *out_handle = handle;
  if (ret == ESP_OK) {
    ESP_LOGI(TAG, "ADC calibration initialized");
  } else if (ret == ESP_ERR_NOT_SUPPORTED || !calibrated) {
    ESP_LOGW(TAG, "eFuse not burnt, skipping ADC software calibration");
  } else {
    ESP_LOGE(TAG, "ADC calibration failed: %s", esp_err_to_name(ret));
  }
  return calibrated;
}

EspResult<> Battery::deinit_calibration(adc_cali_handle_t handle) {
  if (!handle) return ESP_OK;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
  return adc_cali_delete_scheme_curve_fitting(handle);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
  return adc_cali_delete_scheme_line_fitting(handle);
#else
  return ESP_OK;
#endif
}

EspResult<> Battery::init() {
  if (adc_handle_) return ESP_OK;

  if (use_board_config_) {
    config_ = Config{
        .unit = config::Battery::ADC_UNIT,
        .channel = config::Battery::ADC_CHANNEL,
        .atten = config::Battery::ADC_ATTEN,
        .voltage_divider = config::Battery::VOLTAGE_DIVIDER,
        .measurement_offset = config::Battery::MEASUREMENT_OFFSET,
    };
  }

  adc_oneshot_unit_init_cfg_t unit_cfg = {
      .unit_id = config_.unit,
      .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
      .ulp_mode = ADC_ULP_MODE_DISABLE,
  };
  if (EspError err = adc_oneshot_new_unit(&unit_cfg, &adc_handle_)) {
    return err.log(TAG, "Failed to create ADC oneshot unit");
  }

  adc_oneshot_chan_cfg_t chan_cfg = {
      .atten = config_.atten,
      .bitwidth = ADC_BITWIDTH_DEFAULT,
  };
  if (EspError err = adc_oneshot_config_channel(adc_handle_, config_.channel, &chan_cfg)) {
    reset();
    return err.log(TAG, "Failed to configure ADC channel");
  }

  init_calibration(config_.unit, config_.channel, config_.atten, &cali_handle_);

  ESP_LOGI(TAG, "Battery ADC initialized");
  return ESP_OK;
}

EspResult<> Battery::reset() {
  esp_err_t final_err = ESP_OK;

  if (cali_handle_) {
    EspResult<> cali_res = deinit_calibration(std::exchange(cali_handle_, nullptr));
    if (!cali_res) final_err = cali_res.error();
  }

  if (adc_handle_) {
    esp_err_t adc_err = adc_oneshot_del_unit(std::exchange(adc_handle_, nullptr));
    if (final_err == ESP_OK) final_err = adc_err;
  }

  return final_err;
}

EspResult<float> Battery::read_voltage() {
  if (!adc_handle_) return ESP_ERR_INVALID_STATE;

  int adc_raw = 0;
  if (EspError err = adc_oneshot_read(adc_handle_, config_.channel, &adc_raw)) {
    return err.log(TAG, "adc_oneshot_read failed");
  }

  int voltage_mv = 0;
  if (cali_handle_) {
    if (EspError err = adc_cali_raw_to_voltage(cali_handle_, adc_raw, &voltage_mv)) {
      return err.log(TAG, "adc_cali_raw_to_voltage failed");
    }
  } else {
    // Fallback when factory eFuse calibration is missing: ~3100mV max at 12dB, 12-bit ADC.
    voltage_mv = (adc_raw * 3100) / 4095;
    ESP_LOGW(TAG, "Using uncalibrated fallback ADC conversion");
  }

  float voltage =
      (static_cast<float>(voltage_mv) * config_.voltage_divider / 1000.0f) / config_.measurement_offset;
  return voltage;
}

EspResult<uint8_t> Battery::read_level() {
  EspResult<float> voltage = read_voltage();
  if (!voltage) return voltage.error();

  uint8_t level = voltage_to_level(*voltage);
  ESP_LOGD(TAG, "Battery voltage: %.2f V, level: %u%%", *voltage, level);
  return level;
}

}  // namespace halpp
