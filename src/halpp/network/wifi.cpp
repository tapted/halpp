#include "halpp/network/wifi.hpp"

#include <algorithm>
#include <esp_dpp.h>
#include <esp_event.h>
#include <esp_random.h>
#include <esp_wifi.h>
#include <string.h>
#include <string>

#include "espbase/nvs_store.hpp"

namespace halpp {

static constexpr const char TAG[] = "WIFI_HAL";
static constexpr const char NAMESPACE[] = "HALPP_WIFI";
static constexpr const char SSID_KEY[] = "wifi_ssid";
static constexpr const char PASS_KEY[] = "wifi_pass";
static constinit std::string dpp_uri;
static SemaphoreHandle_t uri_ready_sem_ = nullptr;

namespace {

// Auto-reconnect backoff: 1, 2, 4, ... s, capped at 60 s, each with +/-12.5% jitter.
constexpr uint32_t kRetryInitialMs = 1000;
constexpr uint32_t kRetryMaxMs = 60000;
constexpr uint8_t kRetryMaxShift = 6;  // kRetryInitialMs << 6 exceeds kRetryMaxMs.

uint32_t retry_delay_ms(uint8_t retries) {
  const uint32_t base =
      std::min(kRetryInitialMs << std::min(retries, kRetryMaxShift), kRetryMaxMs);
  return base - base / 8 + esp_random() % (base / 4 + 1);
}

// https://github.com/espressif/esp-idf/blob/v6.0.2/examples/wifi/wifi_easy_connect/dpp-enrollee/main/dpp_enrollee_main.c
EspResult<std::string> start_dpp_provisioning(const std::string& listen_channel) {
  uri_ready_sem_ = xSemaphoreCreateBinary();
  if (!uri_ready_sem_) return ESP_ERR_NO_MEM;

  if (EspError err = esp_supp_dpp_init()) {
    return err.log(TAG, "Failed to initialize DPP supplicant");
  }

  // Generates Bootstrap Information. This asynchronously posts WIFI_EVENT_DPP_URI_READY
  if (EspError err = esp_supp_dpp_bootstrap_gen(listen_channel.c_str(), DPP_BOOTSTRAP_QR_CODE,
                                                nullptr, nullptr)) {
    return err.log(TAG, "Failed to generate DPP bootstrap info");
  }

  ESP_LOGI(TAG, "DPP provisioning initialized. Waiting for URI generation...");

  // Block the main task until the event handler catches the URI and gives the semaphore
  if (xSemaphoreTake(uri_ready_sem_, pdMS_TO_TICKS(5000)) != pdTRUE) {
    return EspError(ESP_ERR_TIMEOUT).log(TAG, "Timed out waiting for DPP URI");
  }

  vSemaphoreDelete(uri_ready_sem_);
  uri_ready_sem_ = nullptr;

  ESP_LOGI(TAG, "DPP URI Generated! [%s]. Starting Wifi.", dpp_uri.c_str());
  if (EspError err = esp_wifi_start()) {
    err.log(TAG, "Failed to start Wi-Fi radio for DPP.");
    // Continue? Maybe something else started it already.
  }

  return std::move(dpp_uri);
}
}  // namespace

void WifiSta::start(const WifiConfig& config) {
  if (initialized_.load()) {
    if (config.on_ready) config.on_ready(ESP_ERR_INVALID_STATE, config.ctx);
    return;
  }
  config_ = config;
  clear_retry_state();

  ESP_LOGI(TAG, "Spawning background WiFi initialization on Core 0 from Core %d", xPortGetCoreID());

  // Spawn the blocking radio setup on Core 0
  BaseType_t res = xTaskCreatePinnedToCore(
      [](void* arg) -> void {
        WifiSta* self = static_cast<WifiSta*>(arg);
        EspResult<std::string> final_result = self->perform_background_init();
        if (self->config_.on_ready) {
          self->config_.on_ready(final_result, self->config_.ctx);
        }
        vTaskDelete(nullptr);
      },
      "wifi_boot", 4096, this, 5, nullptr, 0 /* PRO_CPU */);

  if (res != pdPASS) {
    if (config_.on_ready) config_.on_ready(ESP_ERR_NO_MEM, config_.ctx);
  }
}

EspResult<std::string> WifiSta::perform_background_init() {
  // 0. Ensure LwIP / esp_netif is initialized (safe/idempotent if NetStack::start(false) was used)
  if (EspError err = esp_netif_init()) return err.log(TAG, "esp_netif_init");

  // 1. Create the Station Netif
  netif_sta_ = esp_netif_create_default_wifi_sta();
  if (!netif_sta_) return ESP_ERR_NO_MEM;

  // 2. Init the Driver (BLOCKING: ~500ms RF Calibration)
  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  if (esp_err_t err = esp_wifi_init(&cfg)) {
    if (err == ESP_ERR_INVALID_STATE) {
      ESP_LOGW(TAG, "esp_wifi_init() gave ESP_ERR_INVALID_STATE. Stopping wifi. Assuming inited.");
      esp_wifi_stop();  // Stop to ensure the netif sees the connection events.
    } else {
      esp_netif_destroy(netif_sta_);
      netif_sta_ = nullptr;
      return err;
    }
  }

  // 3. Register Event Handlers
  esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &event_trampoline, this,
                                      &wifi_handler_);
  esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &event_trampoline, this,
                                      &ip_handler_);

  esp_wifi_set_mode(WIFI_MODE_STA);

  // 4. Configure Credentials
  wifi_config_t wifi_config = {};
  wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
  // Scan all channels and pick the strongest BSSID so multi-AP/mesh networks don't latch onto a
  // distant AP that happens to beacon first on channel 1.
  wifi_config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
  wifi_config.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;

  if (config_.ssid && config_.password) {
    // Explicit config passed.
    strlcpy((char*)wifi_config.sta.ssid, config_.ssid, sizeof(wifi_config.sta.ssid));
    strlcpy((char*)wifi_config.sta.password, config_.password, sizeof(wifi_config.sta.password));
  } else if (!config_.ignore_stored_credentials) {
    auto store = NvsStore::open(NAMESPACE);
    if (store &&
        store->get_string(SSID_KEY, (char*)wifi_config.sta.ssid, sizeof(wifi_config.sta.ssid)) &&
        store->get_string(PASS_KEY, (char*)wifi_config.sta.password,
                          sizeof(wifi_config.sta.password))) {
      ESP_LOGI(TAG, "Loaded Wi-Fi credentials from NVS: SSID=%s", wifi_config.sta.ssid);
    }
  }

  // Check if we need to provision
  if (wifi_config.sta.ssid[0] == '\0') {
    ESP_LOGI(TAG, "No Wi-Fi credentials provided or stored. Starting DPP provisioning...");
    provisioning_.store(true);
    initialized_.store(true);
    // Returns the QR code string
    return start_dpp_provisioning("6");
  }

  esp_wifi_set_config(WIFI_IF_STA, &wifi_config);

  initialized_.store(true);

  // 5. Start the Radio (BLOCKING: ~100-200ms)
  // This triggers WIFI_EVENT_STA_START asynchronously
  if (esp_err_t err = esp_wifi_start()) {
    reset();  // Graceful rollback
    return err;
  }

  return std::string{};  // Success (Empty string indicates no provisioning needed)
}

void WifiSta::clear_retry_state() {
  main_loop.cancel_delayed(retry_timer_);
  retry_timer_ = {};
  retries_ = 0;
  radio_off_ = false;
  manual_disconnect_ = false;
  connected_.store(false);
}

// Schedules the next retry on main_loop and advances the backoff. Returns false (after logging) if
// no delayed-task slot was available.
bool WifiSta::schedule_retry() {
  const uint32_t delay_ms = retry_delay_ms(retries_);
  if (retries_ < UINT8_MAX) ++retries_;
  main_loop.cancel_delayed(retry_timer_);
  retry_timer_ = main_loop.post_delayed<&WifiSta::on_retry_timer>(delay_ms, this);
  if (!retry_timer_) {
    ESP_LOGE(TAG, "No main_loop delayed-task slot for Wi-Fi retry.");
    return false;
  }
  ESP_LOGD(TAG, "Wi-Fi retry #%u in %lu ms.", retries_, static_cast<unsigned long>(delay_ms));
  return true;
}

void WifiSta::on_disconnected_loop() {
  // Ignore stale events: reconnected since, manual disconnect, or the radio is (being) stopped.
  if (!initialized_.load() || manual_disconnect_ || radio_off_ || connected_.load()) return;

  const unsigned reason = last_reason_.load(std::memory_order_relaxed);
  if (retries_ == 0) {
    ESP_LOGW(TAG, "Wi-Fi not connected (reason %u); retrying with backoff%s.", reason,
             config_.radio_off_between_retries ? ", radio off between attempts" : "");
  } else {
    ESP_LOGD(TAG, "Wi-Fi attempt #%u failed (reason %u).", retries_, reason);
  }

  if (!schedule_retry()) {
    esp_wifi_connect();  // Degrade to an immediate retry rather than stalling forever.
    return;
  }
  // Never stop the radio during DPP provisioning: it needs to keep listening.
  if (config_.radio_off_between_retries && !provisioning_.load()) {
    radio_off_ = esp_wifi_stop() == ESP_OK;
  }
}

void WifiSta::on_got_ip_loop() {
  if (retries_ > 0) ESP_LOGI(TAG, "Wi-Fi reconnected after %u retries.", retries_);
  main_loop.cancel_delayed(retry_timer_);
  retry_timer_ = {};
  retries_ = 0;
}

void WifiSta::on_retry_timer() {
  retry_timer_ = {};
  if (!initialized_.load() || manual_disconnect_ || connected_.load()) return;

  esp_err_t err;
  if (radio_off_) {
    radio_off_ = false;
    err = esp_wifi_start();  // WIFI_EVENT_STA_START calls esp_wifi_connect().
    if (err != ESP_OK) radio_off_ = true;
  } else {
    err = esp_wifi_connect();
  }
  if (err != ESP_OK) {
    // No disconnect event will follow, so keep the retry chain going from here.
    ESP_LOGW(TAG, "Wi-Fi retry failed to start: %s", esp_err_to_name(err));
    schedule_retry();
  }
}

void WifiSta::reset() {
  if (initialized_.exchange(false)) {
    // 1. Deafen the events immediately to prevent auto-reconnect loops
    if (wifi_handler_)
      esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_handler_);
    if (ip_handler_)
      esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, ip_handler_);
    wifi_handler_ = nullptr;
    ip_handler_ = nullptr;

    clear_retry_state();
    provisioning_.store(false);

    // 2. Shut down hardware
    esp_wifi_disconnect();
    esp_wifi_stop();
    esp_wifi_deinit();

    if (netif_sta_) {
      esp_netif_destroy(netif_sta_);
      netif_sta_ = nullptr;
    }
  }
}

EspResult<> WifiSta::disconnect() {
  if (!initialized_.load()) return ESP_ERR_INVALID_STATE;
  manual_disconnect_ = true;
  main_loop.cancel_delayed(retry_timer_);
  retry_timer_ = {};
  if (radio_off_) return ESP_OK;
  return esp_wifi_disconnect();
}

EspResult<> WifiSta::reconnect() {
  if (!initialized_.load()) return ESP_ERR_INVALID_STATE;
  manual_disconnect_ = false;
  main_loop.cancel_delayed(retry_timer_);
  retry_timer_ = {};
  retries_ = 0;
  if (radio_off_) {
    radio_off_ = false;
    esp_err_t err = esp_wifi_start();  // WIFI_EVENT_STA_START calls esp_wifi_connect().
    if (err != ESP_OK) radio_off_ = true;
    return err;
  }
  return esp_wifi_connect();
}

EspResult<> WifiSta::set_max_tx_power_dbm(int8_t dbm) {
  if (!initialized_.load()) return ESP_ERR_INVALID_STATE;
  const int8_t clamped_dbm = std::clamp<int8_t>(dbm, 2, 20);
  return esp_wifi_set_max_tx_power(static_cast<int8_t>(clamped_dbm * 4));
}

EspResult<int8_t> WifiSta::get_rssi() const {
  if (!initialized_.load()) return ESP_ERR_INVALID_STATE;
  int rssi = 0;
  if (esp_err_t err = esp_wifi_sta_get_rssi(&rssi); err != ESP_OK) {
    return err;
  }
  return static_cast<int8_t>(std::clamp(rssi, -127, 0));
}

void WifiSta::update_adaptive_tx_power() {
  if (!initialized_.load() || !config_.adaptive_tx_power) return;

  const int8_t ceiling =
      config_.max_tx_power_dbm > 0 ? std::clamp<int8_t>(config_.max_tx_power_dbm, 2, 20) : 20;
  auto rssi = get_rssi();
  if (!rssi) return;

  int8_t target_dbm = ceiling;
  int32_t low_thresh = 0;
  if (*rssi >= -55) {
    target_dbm = std::min<int8_t>(ceiling, 12);
    low_thresh = -65;
  } else if (*rssi >= -68) {
    target_dbm = std::min<int8_t>(ceiling, 15);
    low_thresh = -72;
  }

  set_max_tx_power_dbm(target_dbm).log_error(TAG, "Failed to set adaptive TX power");
  if (target_dbm < ceiling) {
    esp_wifi_set_rssi_threshold(low_thresh);
  }
  ESP_LOGI(TAG, "Adaptive TX power: RSSI=%d dBm -> %d dBm", *rssi, target_dbm);
}

void WifiSta::event_trampoline(void* arg, esp_event_base_t event_base, int32_t event_id,
                               void* event_data) {
  WifiSta* instance = static_cast<WifiSta*>(arg);

  if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
    if (instance->config_.max_tx_power_dbm > 0) {
      const int8_t clamped = std::clamp<int8_t>(instance->config_.max_tx_power_dbm, 2, 20);
      esp_wifi_set_max_tx_power(static_cast<int8_t>(clamped * 4));
    }
    if (instance->is_provisioning()) {
      ESP_LOGI(TAG, "Driver started. Beginning DPP listening phase.");
      esp_supp_dpp_start_listen();
    } else {
      ESP_LOGI(TAG, "Driver started. Connecting...");
      esp_wifi_connect();
    }

  } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_DPP_URI_READY && event_data) {
    wifi_event_dpp_uri_ready_t* uri_ready = static_cast<wifi_event_dpp_uri_ready_t*>(event_data);
    dpp_uri = std::string(uri_ready->uri, uri_ready->uri_data_len);
    if (uri_ready_sem_) xSemaphoreGive(uri_ready_sem_);

  } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_DPP_CFG_RECVD) {
    ESP_LOGI(TAG, "DPP Configuration received from Android!");
    auto* cfg_received = static_cast<wifi_event_dpp_config_received_t*>(event_data);
    wifi_config_t dpp_cfg = cfg_received->wifi_cfg;
    dpp_cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    dpp_cfg.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    esp_wifi_set_config(WIFI_IF_STA, &dpp_cfg);
    esp_wifi_connect();

  } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_DPP_FAILED) {
    wifi_event_dpp_failed_t* dpp_failed = static_cast<wifi_event_dpp_failed_t*>(event_data);
    ESP_LOGE(TAG, "DPP Authentication Failed. Reason: 0x%x (%s). Restarting listen...",
             dpp_failed->failure_reason, esp_err_to_name(dpp_failed->failure_reason));
    esp_supp_dpp_start_listen();

  } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_BSS_RSSI_LOW && event_data) {
    if (instance->config_.adaptive_tx_power) {
      auto* rssi_evt = static_cast<wifi_event_bss_rssi_low_t*>(event_data);
      const int8_t ceiling = instance->config_.max_tx_power_dbm > 0
                                 ? std::clamp<int8_t>(instance->config_.max_tx_power_dbm, 2, 20)
                                 : 20;
      ESP_LOGI(TAG, "RSSI dropped to %ld dBm; restoring TX power to %d dBm",
               static_cast<long>(rssi_evt->rssi), ceiling);
      esp_wifi_set_max_tx_power(static_cast<int8_t>(ceiling * 4));
    }

  } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
    const uint8_t reason =
        event_data ? static_cast<const wifi_event_sta_disconnected_t*>(event_data)->reason : 0;

    if (instance->config_.adaptive_tx_power) {
      const int8_t ceiling = instance->config_.max_tx_power_dbm > 0
                                 ? std::clamp<int8_t>(instance->config_.max_tx_power_dbm, 2, 20)
                                 : 20;
      esp_wifi_set_max_tx_power(static_cast<int8_t>(ceiling * 4));
    }

    const bool was_connected = instance->connected_.exchange(false);
    if (was_connected) {
      ESP_LOGW(TAG, "Disconnected from AP (reason %u).", reason);
      if (instance->config_.on_disconnected) instance->config_.on_disconnected(instance->config_.ctx);
    }

    if (instance->config_.auto_reconnect) {
      // Backoff state is owned by main_loop; it filters manual disconnects and radio stops.
      instance->last_reason_.store(reason, std::memory_order_relaxed);
      if (!main_loop.push<&WifiSta::on_disconnected_loop>(instance)) {
        esp_wifi_connect();  // Queue full: degrade to an immediate retry.
      }
    } else if (!was_connected) {
      ESP_LOGW(TAG, "Could not connect to AP (reason %u).", reason);
    }
  } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
    ip_event_got_ip_t* event = static_cast<ip_event_got_ip_t*>(event_data);
    ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));

    instance->connected_.store(true);
    main_loop.push<&WifiSta::on_got_ip_loop>(instance);

    if (instance->config_.adaptive_tx_power) {
      instance->update_adaptive_tx_power();
    }

    if (instance->config_.on_got_ip) {
      instance->config_.on_got_ip(event->ip_info, instance->config_.ctx);
    }

    wifi_config_t conf;
    if (instance->is_provisioning() && esp_wifi_get_config(WIFI_IF_STA, &conf) == ESP_OK) {
      size_t ssid_len = strnlen(reinterpret_cast<char*>(conf.sta.ssid), sizeof(conf.sta.ssid));
      size_t pass_len =
          strnlen(reinterpret_cast<char*>(conf.sta.password), sizeof(conf.sta.password));

      std::string ssid(reinterpret_cast<char*>(conf.sta.ssid), ssid_len);
      std::string password(reinterpret_cast<char*>(conf.sta.password), pass_len);

      ESP_LOGI(TAG, "Captured credentials for SSID: %s", ssid.c_str());

      auto store = NvsStore::open(NAMESPACE);
      if (store) {
        store->set_string(SSID_KEY, ssid.c_str()).log_error(TAG, "set_ssid");
        store->set_string(PASS_KEY, password.c_str()).log_error(TAG, "set_pass");
        store->commit().log_error(TAG, "commit ssid/pass");
      } else {
        store.strip().log_error(TAG, "Failed to open NVS store for saving Wi-Fi credentials");
      }
      // Provisioning is complete. Cleanly kill the DPP stack.
      esp_supp_dpp_stop_listen();
      esp_supp_dpp_deinit();
      instance->provisioning_.store(false);
    }
  }
}

}  // namespace halpp