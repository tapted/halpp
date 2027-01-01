#include "halpp/i2c/i2c_master.hpp"

#include <algorithm>
#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_log.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#if __has_include(<hal/i2c_periph.h>)
#include <hal/i2c_periph.h>
#elif __has_include(<soc/i2c_periph.h>)
#include <soc/i2c_periph.h>
#endif

#include "halpp/config.hpp"

using I2CConfig = halpp::config::I2CConfig;

namespace {
static constexpr char TAG[] = "I2C_Master";

constexpr uint32_t kHwClearWaitUs =
    std::max<uint32_t>(150u, I2CConfig::CLK_SPEED > 0 ? (12u * 1'000'000u) / I2CConfig::CLK_SPEED
                                                      : 150u);

// Clock up to 18 SCL pulses at 50 kHz in open-drain GPIO mode until SDA is released,
// then emit a clean STOP condition (SDA 0->1 while SCL=1).
// Works reliably on ESP32-S3 where i2c_master_bus_reset() relies on the hardware
// scl_rst_slv_en FSM, whose completion check (i2c_ll_master_is_bus_clear_done) is a
// stub in ESP-IDF, never emits STOP, and fails before device clock timing is programmed.
void bitbang_recover_bus(gpio_num_t sda, gpio_num_t scl, bool enable_pullup) {
  constexpr uint32_t kHalfPeriodUs = 10;  // 50 kHz (generous margin for 4.7k pull-up rise time)

  gpio_hold_dis(sda);
  gpio_hold_dis(scl);

  // Release both lines before switching to GPIO open-drain so neither glitches LOW.
  gpio_set_level(sda, 1);
  gpio_set_level(scl, 1);
  gpio_set_direction(sda, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_direction(scl, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_pulldown_dis(sda);
  gpio_pulldown_dis(scl);
  if (enable_pullup) {
    gpio_pullup_en(sda);
    gpio_pullup_en(scl);
  } else {
    gpio_pullup_dis(sda);
    gpio_pullup_dis(scl);
  }
  esp_rom_delay_us(kHalfPeriodUs);

  // Clock up to 18 SCL pulses (two byte frames) while a slave holds SDA LOW.
  for (int i = 0; i < 18 && gpio_get_level(sda) == 0; ++i) {
    gpio_set_level(scl, 0);
    esp_rom_delay_us(kHalfPeriodUs);
    gpio_set_level(scl, 1);
    esp_rom_delay_us(kHalfPeriodUs);
  }

  // Emit a clean STOP condition: pull SDA LOW while SCL is LOW, then release SCL then SDA.
  gpio_set_level(scl, 0);
  esp_rom_delay_us(kHalfPeriodUs);
  gpio_set_level(sda, 0);
  esp_rom_delay_us(kHalfPeriodUs);
  gpio_set_level(scl, 1);
  esp_rom_delay_us(kHalfPeriodUs);
  gpio_set_level(sda, 1);
  esp_rom_delay_us(kHalfPeriodUs);
}

void reconnect_i2c_pins(gpio_num_t sda, gpio_num_t scl, int port_id) {
  gpio_set_level(sda, 1);
  gpio_set_level(scl, 1);
  esp_rom_gpio_connect_out_signal(sda, i2c_periph_signal[port_id].sda_out_sig, false, false);
  esp_rom_gpio_connect_in_signal(sda, i2c_periph_signal[port_id].sda_in_sig, false);
  esp_rom_gpio_connect_out_signal(scl, i2c_periph_signal[port_id].scl_out_sig, false, false);
  esp_rom_gpio_connect_in_signal(scl, i2c_periph_signal[port_id].scl_in_sig, false);
}
}  // namespace

bool I2CMaster::_initialized = false;

I2CMaster::I2CMaster() {
  ESP_LOGI(TAG, "Initializing I2C master bus...");

  // Check for a stuck bus BEFORE attaching the I2C peripheral (e.g. a VBAT/3V3-backed
  // slave interrupted mid-read by a reset or flash). Using gpio_set_direction() rather
  // than gpio_config() avoids ESP-IDF v6 esp_gpio_reserve() conflict warnings.
  if constexpr (I2CConfig::PIN_SDA != GPIO_NUM_NC && I2CConfig::PIN_SCL != GPIO_NUM_NC) {
    gpio_set_direction(I2CConfig::PIN_SDA, GPIO_MODE_INPUT);
    gpio_set_direction(I2CConfig::PIN_SCL, GPIO_MODE_INPUT);
    gpio_pulldown_dis(I2CConfig::PIN_SDA);
    gpio_pulldown_dis(I2CConfig::PIN_SCL);
    if constexpr (I2CConfig::ENABLE_PULLUP) {
      gpio_pullup_en(I2CConfig::PIN_SDA);
      gpio_pullup_en(I2CConfig::PIN_SCL);
    } else {
      gpio_pullup_dis(I2CConfig::PIN_SDA);
      gpio_pullup_dis(I2CConfig::PIN_SCL);
    }
    esp_rom_delay_us(5);

    const int sda = gpio_get_level(I2CConfig::PIN_SDA);
    const int scl = gpio_get_level(I2CConfig::PIN_SCL);
    if (sda == 0 || scl == 0) {
      ESP_LOGW(TAG, "I2C bus stuck at init (sda=%d, scl=%d); running GPIO bus recovery...", sda,
               scl);
      bitbang_recover_bus(I2CConfig::PIN_SDA, I2CConfig::PIN_SCL, I2CConfig::ENABLE_PULLUP);
      ESP_LOGI(TAG, "I2C bus recovery complete (sda=%d, scl=%d)",
               gpio_get_level(I2CConfig::PIN_SDA), gpio_get_level(I2CConfig::PIN_SCL));
    }
  }

  i2c_master_bus_config_t bus_config = {
      .i2c_port = I2CConfig::BUS_NUM,
      .sda_io_num = I2CConfig::PIN_SDA,
      .scl_io_num = I2CConfig::PIN_SCL,
      .clk_source = I2C_CLK_SRC_DEFAULT,
      .glitch_ignore_cnt = 7,
      .intr_priority = 0,
      .trans_queue_depth = 0,
      .flags =
          {
              .enable_internal_pullup = I2CConfig::ENABLE_PULLUP,
              .allow_pd = false,
          },
  };

  if (EspError err = i2c_new_master_bus(&bus_config, &_bus_handle)) {
    err.log(TAG, "Failed to create I2C master bus");
    return;
  }
  _initialized = true;
}

I2CMaster::~I2CMaster() {
  // Never reached.
}

esp_err_t I2CMaster::_deinit() {
  if (_bus_handle) {
    if (EspError err = i2c_del_master_bus(_bus_handle)) {
      return err.log(TAG, "Failed to delete I2C master bus");
    }
    _bus_handle = nullptr;
    ESP_LOGI(TAG, "I2C master deinitialized");
  }
  return ESP_OK;
}

// ============================================================================
// Device Management
// ============================================================================

EspResult<I2CDevice> I2CMaster::add_device(uint8_t device_addr, uint32_t scl_speed_hz,
                                           uint32_t scl_wait_us,
                                           i2c_addr_bit_len_t dev_addr_length) {
  if (!_bus_handle) {
    ESP_LOGE(TAG, "I2C not initialized");
    return ESP_ERR_INVALID_STATE;
  }

  i2c_device_config_t config = {
      .dev_addr_length = dev_addr_length,
      .device_address = device_addr,
      .scl_speed_hz = scl_speed_hz == 0 ? I2CConfig::CLK_SPEED : scl_speed_hz,
      .scl_wait_us = scl_wait_us,
      .flags = {.disable_ack_check = 0},
  };

  i2c_master_dev_handle_t raw_handle = nullptr;
  esp_err_t ret = i2c_master_bus_add_device(_bus_handle, &config, &raw_handle);

  return ret == ESP_OK ? I2CDevice(raw_handle) : EspResult<I2CDevice>(ret);
}

// ============================================================================
// Utility Functions
// ============================================================================
esp_err_t I2CMaster::wait_all_done(uint32_t timeout_ms) {
  if (!_bus_handle) {
    ESP_LOGE(TAG, "I2C not initialized");
    return ESP_ERR_INVALID_STATE;
  }

  return i2c_master_bus_wait_all_done(_bus_handle, timeout_ms);
}

esp_err_t I2CMaster::reset() {
  if (!_bus_handle) {
    ESP_LOGE(TAG, "I2C not initialized");
    return ESP_ERR_INVALID_STATE;
  }
  esp_err_t err = i2c_master_bus_reset(_bus_handle);
  if (err == ESP_OK) {
    // On ESP32-S3, i2c_ll_master_is_bus_clear_done() is a stub returning false, so
    // i2c_master_bus_reset() returns while HW clear-bus SCL pulses are still in flight.
    esp_rom_delay_us(kHwClearWaitUs);
    if constexpr (I2CConfig::PIN_SCL != GPIO_NUM_NC) {
      for (int i = 0; i < 50 && gpio_get_level(I2CConfig::PIN_SCL) == 0; ++i) {
        esp_rom_delay_us(100);
      }
    }
  }
  return err;
}

bool I2CMaster::recover_if_stuck() {
  if (!_bus_handle) return false;
  if constexpr (I2CConfig::PIN_SDA == GPIO_NUM_NC || I2CConfig::PIN_SCL == GPIO_NUM_NC) {
    return false;
  } else {
    const int sda = gpio_get_level(I2CConfig::PIN_SDA);
    const int scl = gpio_get_level(I2CConfig::PIN_SCL);
    if (sda != 0 && scl != 0) return false;

    ESP_LOGW(TAG, "I2C bus stuck (sda=%d, scl=%d); running GPIO bus recovery...", sda, scl);
    if constexpr (I2CConfig::BUS_NUM < SOC_I2C_NUM) {
      bitbang_recover_bus(I2CConfig::PIN_SDA, I2CConfig::PIN_SCL, I2CConfig::ENABLE_PULLUP);
      ESP_LOGI(TAG, "I2C GPIO bit-bang done (sda=%d, scl=%d)",
               gpio_get_level(I2CConfig::PIN_SDA), gpio_get_level(I2CConfig::PIN_SCL));
      reconnect_i2c_pins(I2CConfig::PIN_SDA, I2CConfig::PIN_SCL, I2CConfig::BUS_NUM);
    }

    if (EspError err = reset()) {
      err.log(TAG, "I2C bus reset failed");
    } else {
      ESP_LOGI(TAG, "I2C bus recovery complete (sda=%d, scl=%d)",
               gpio_get_level(I2CConfig::PIN_SDA), gpio_get_level(I2CConfig::PIN_SCL));
    }
    return true;
  }
}

esp_err_t I2CMaster::probe(uint8_t device_addr) {
  if (!_bus_handle) {
    ESP_LOGE(TAG, "I2C not initialized");
    return ESP_ERR_INVALID_STATE;
  }

  return i2c_master_probe(_bus_handle, device_addr, I2CConfig::TIMEOUT_MS);
}

esp_err_t I2CMaster::scan(uint8_t* found_devices, size_t* count, size_t max_count) const {
  if (!_bus_handle) {
    ESP_LOGE(TAG, "I2C not initialized");
    return ESP_ERR_INVALID_STATE;
  }

  if (!found_devices || !count) {
    return ESP_ERR_INVALID_ARG;
  }

  *count = 0;
  ESP_LOGI(TAG, "Scanning I2C bus...");

  for (uint8_t addr = 0x08; addr < 0x78; addr++) {
    if (i2c_master_probe(_bus_handle, addr, 100) == ESP_OK) {
      ESP_LOGI(TAG, "Found device at 0x%02X", addr);
      if (*count < max_count) {
        found_devices[*count] = addr;
        (*count)++;
      }
    }
  }

  ESP_LOGI(TAG, "Scan complete. Found %d device(s)", *count);
  return ESP_OK;
}
