#include "halpp/i2c/i2c_master.hpp"

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_log.h>

#include "halpp/config.hpp"

using I2CConfig = halpp::config::I2CConfig;

namespace {
static constexpr char TAG[] = "I2C_Master";
}

bool I2CMaster::_initialized = false;

I2CMaster::I2CMaster() {
  ESP_LOGI(TAG, "Initializing I2C master bus...");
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
  recover_if_stuck();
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
  return i2c_master_bus_reset(_bus_handle);
}

bool I2CMaster::recover_if_stuck() {
  if (!_bus_handle) return false;
  if constexpr (I2CConfig::PIN_SDA == GPIO_NUM_NC || I2CConfig::PIN_SCL == GPIO_NUM_NC) {
    return false;
  } else {
    const int sda = gpio_get_level(I2CConfig::PIN_SDA);
    const int scl = gpio_get_level(I2CConfig::PIN_SCL);
    if (sda != 0 && scl != 0) return false;

    ESP_LOGW(TAG, "I2C bus stuck (sda=%d, scl=%d); clocking bus recovery...", sda, scl);
    if (EspError err = i2c_master_bus_reset(_bus_handle)) {
      err.log(TAG, "I2C bus recovery failed");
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
