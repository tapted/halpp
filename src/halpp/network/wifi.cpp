#include "halpp/network/wifi.hpp"

#include <algorithm>
#include <esp_dpp.h>
#include <esp_event.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <limits>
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

const char* disconnect_reason_name(uint8_t reason) {
  switch (reason) {
    case WIFI_REASON_UNSPECIFIED:
      return "UNSPECIFIED";
    case WIFI_REASON_AUTH_EXPIRE:
      return "AUTH_EXPIRE";
    case WIFI_REASON_AUTH_LEAVE:
      return "AUTH_LEAVE";
    case WIFI_REASON_DISASSOC_DUE_TO_INACTIVITY:
      return "INACTIVITY";
    case WIFI_REASON_ASSOC_TOOMANY:
      return "ASSOC_TOOMANY";
    case WIFI_REASON_ASSOC_LEAVE:
      return "ASSOC_LEAVE";
    case WIFI_REASON_MIC_FAILURE:
      return "MIC_FAILURE";
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
      return "4WAY_TIMEOUT";
    case WIFI_REASON_GROUP_KEY_UPDATE_TIMEOUT:
      return "GROUP_KEY_TIMEOUT";
    case WIFI_REASON_802_1X_AUTH_FAILED:
      return "802_1X_AUTH_FAIL";
    case WIFI_REASON_BEACON_TIMEOUT:
      return "BEACON_TIMEOUT";
    case WIFI_REASON_NO_AP_FOUND:
      return "NO_AP_FOUND";
    case WIFI_REASON_AUTH_FAIL:
      return "AUTH_FAIL";
    case WIFI_REASON_ASSOC_FAIL:
      return "ASSOC_FAIL";
    case WIFI_REASON_HANDSHAKE_TIMEOUT:
      return "HANDSHAKE_TIMEOUT";
    case WIFI_REASON_CONNECTION_FAIL:
      return "CONNECTION_FAIL";
    case WIFI_REASON_AP_TSF_RESET:
      return "AP_TSF_RESET";
    case WIFI_REASON_ROAMING:
      return "ROAMING";
    case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY:
      return "NO_COMPAT_SECURITY";
    case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD:
      return "AUTHMODE_THRESHOLD";
    case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD:
      return "RSSI_THRESHOLD";
    default:
      return "UNKNOWN";
  }
}

uint32_t apply_jitter_ms(uint32_t base_ms, uint32_t pct) {
  if (base_ms == 0 || pct == 0) return base_ms;
  const uint32_t spread =
      std::max<uint32_t>(1u, static_cast<uint32_t>((static_cast<uint64_t>(base_ms) * pct) / 100u));
  const uint32_t offset = esp_random() % (2u * spread + 1u);
  const uint32_t low = base_ms > spread ? base_ms - spread : 1u;
  return low + offset;
}

uint32_t compute_active_backoff_ms(const WifiConfig& cfg, uint16_t retry_index) {
  const uint32_t initial = std::max<uint32_t>(cfg.reconnect_initial_ms, 100u);
  const uint32_t cap = std::max<uint32_t>(initial, cfg.reconnect_max_backoff_ms);
  const uint32_t shift = std::min<uint32_t>(retry_index, 16u);
  const uint64_t scaled = static_cast<uint64_t>(initial) << shift;
  const uint32_t base = static_cast<uint32_t>(std::min<uint64_t>(scaled, cap));
  return apply_jitter_ms(base, 20u);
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
  if (initialized_.load(std::memory_order_acquire)) {
    if (config.on_ready) config.on_ready(ESP_ERR_INVALID_STATE, config.ctx);
    return;
  }
  config_ = config;
  reset_reconnect_state();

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
    provisioning_ = true;
    initialized_.store(true, std::memory_order_release);
    // Returns the QR code string
    return start_dpp_provisioning("6");
  }

  esp_wifi_set_config(WIFI_IF_STA, &wifi_config);

  initialized_.store(true, std::memory_order_release);

  // 5. Start the Radio (BLOCKING: ~100-200ms)
  // This triggers WIFI_EVENT_STA_START asynchronously
  if (esp_err_t err = esp_wifi_start()) {
    reset();  // Graceful rollback
    return err;
  }

  return std::string{};  // Success (Empty string indicates no provisioning needed)
}

void WifiSta::reset_reconnect_state() {
  cancel_reconnect_timer();
  connected_.store(false, std::memory_order_release);
  manual_disconnect_.store(false, std::memory_order_release);
  radio_sleeping_.store(false, std::memory_order_release);
  disconnect_pending_.store(false, std::memory_order_release);
  pending_disconnect_was_connected_.store(false, std::memory_order_relaxed);
  pending_disconnect_reason_.store(0, std::memory_order_relaxed);
  last_logged_reason_.store(0, std::memory_order_release);
  in_dormant_.store(false, std::memory_order_release);
  retry_count_.store(0, std::memory_order_release);
  outage_start_ms_ = 0;
}

void WifiSta::cancel_reconnect_timer() {
  const uint32_t raw = reconnect_handle_.exchange(0, std::memory_order_acq_rel);
  if (raw != 0 && config_.loop) {
    config_.loop->cancel_delayed(MainLoopBase::DelayedHandle{raw});
  }
}

void WifiSta::schedule_reconnect(uint32_t delay_ms) {
  if (!config_.loop) return;
  cancel_reconnect_timer();
  auto handle = config_.loop->post_delayed<&WifiSta::on_reconnect_timer>(delay_ms, this);
  if (handle) {
    reconnect_handle_.store(handle.value, std::memory_order_release);
  } else {
    ESP_LOGW(TAG, "Failed to schedule Wi-Fi reconnect on main loop");
  }
}

void WifiSta::on_disconnected_loop() {
  if (!disconnect_pending_.exchange(false, std::memory_order_acq_rel)) return;
  if (!initialized_.load(std::memory_order_acquire) || !config_.auto_reconnect ||
      manual_disconnect_.load(std::memory_order_acquire) ||
      connected_.load(std::memory_order_acquire)) {
    return;
  }

  const uint8_t reason = pending_disconnect_reason_.load(std::memory_order_relaxed);
  const bool was_connected = pending_disconnect_was_connected_.load(std::memory_order_relaxed);
  const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);
  const uint16_t prev_retries = retry_count_.load(std::memory_order_relaxed);

  if (prev_retries == 0) {
    outage_start_ms_ = now_ms;
    in_dormant_.store(false, std::memory_order_release);
  }

  const uint32_t elapsed_ms = prev_retries == 0 ? 0u : (now_ms - outage_start_ms_);
  const bool can_sleep_radio = !provisioning_;
  const bool was_dormant = in_dormant_.load(std::memory_order_acquire);
  const bool enter_dormant = can_sleep_radio && config_.reconnect_dormant_ms > 0 &&
                             (was_dormant || elapsed_ms >= config_.reconnect_backoff_window_ms);

  const uint16_t attempts = prev_retries < std::numeric_limits<uint16_t>::max()
                                ? static_cast<uint16_t>(prev_retries + 1u)
                                : prev_retries;
  retry_count_.store(attempts, std::memory_order_release);

  const uint8_t prev_reason = last_logged_reason_.exchange(reason, std::memory_order_acq_rel);

  if (enter_dormant) {
    if (!was_dormant) {
      in_dormant_.store(true, std::memory_order_release);
      if (prev_retries == 0) {
        ESP_LOGW(TAG, "%s (%s=%u); stopping Wi-Fi radio and polling every %lus.",
                 was_connected ? "Disconnected from AP" : "Could not connect to AP",
                 disconnect_reason_name(reason), reason,
                 static_cast<unsigned long>(config_.reconnect_dormant_ms / 1000u));
      } else {
        ESP_LOGW(TAG,
                 "AP still unavailable after %lus (%u attempts, %s=%u); stopping Wi-Fi radio and "
                 "polling every %lus.",
                 static_cast<unsigned long>(elapsed_ms / 1000u), static_cast<unsigned>(attempts),
                 disconnect_reason_name(reason), reason,
                 static_cast<unsigned long>(config_.reconnect_dormant_ms / 1000u));
      }
    } else if (reason != prev_reason) {
      ESP_LOGW(TAG, "Wi-Fi poll failure reason changed (%s=%u, attempt %u).",
               disconnect_reason_name(reason), reason, static_cast<unsigned>(attempts));
    } else {
      ESP_LOGD(TAG, "Dormant poll attempt %u failed (%s=%u); stopping Wi-Fi radio.",
               static_cast<unsigned>(attempts), disconnect_reason_name(reason), reason);
    }

    radio_sleeping_.store(true, std::memory_order_release);
    if (esp_err_t err = esp_wifi_stop(); err != ESP_OK) {
      radio_sleeping_.store(false, std::memory_order_release);
      ESP_LOGW(TAG, "esp_wifi_stop() failed during dormant backoff: %s", esp_err_to_name(err));
    }
    schedule_reconnect(apply_jitter_ms(config_.reconnect_dormant_ms, 10u));
    return;
  }

  if (prev_retries == 0) {
    if (was_connected) {
      ESP_LOGW(TAG, "Disconnected from AP (%s=%u); reconnecting with backoff.",
               disconnect_reason_name(reason), reason);
    } else {
      ESP_LOGW(TAG, "Could not connect to AP (%s=%u); retrying with backoff.",
               disconnect_reason_name(reason), reason);
    }
  } else if (reason != prev_reason) {
    ESP_LOGW(TAG, "Wi-Fi connect failure reason changed (%s=%u, attempt %u).",
             disconnect_reason_name(reason), reason, static_cast<unsigned>(attempts));
  }

  uint32_t delay_ms = compute_active_backoff_ms(config_, prev_retries);
  if (can_sleep_radio && config_.reconnect_dormant_ms > 0 &&
      elapsed_ms < config_.reconnect_backoff_window_ms) {
    const uint32_t remaining_ms = config_.reconnect_backoff_window_ms - elapsed_ms;
    if (delay_ms > remaining_ms && remaining_ms >= config_.reconnect_initial_ms) {
      delay_ms = remaining_ms;
    }
  }
  ESP_LOGD(TAG, "Wi-Fi retry #%u in %lu ms (%s=%u).", static_cast<unsigned>(attempts),
           static_cast<unsigned long>(delay_ms), disconnect_reason_name(reason), reason);
  schedule_reconnect(delay_ms);
}

void WifiSta::on_reconnect_timer() {
  if (reconnect_handle_.exchange(0, std::memory_order_acq_rel) == 0) return;
  if (!initialized_.load(std::memory_order_acquire) || !config_.auto_reconnect ||
      manual_disconnect_.load(std::memory_order_acquire) ||
      connected_.load(std::memory_order_acquire)) {
    return;
  }

  const unsigned next_attempt =
      static_cast<unsigned>(retry_count_.load(std::memory_order_relaxed)) + 1u;
  if (radio_sleeping_.exchange(false, std::memory_order_acq_rel)) {
    ESP_LOGD(TAG, "Waking Wi-Fi radio for reconnect attempt #%u.", next_attempt);
    if (esp_err_t err = esp_wifi_start(); err != ESP_OK) {
      ESP_LOGW(TAG, "esp_wifi_start() failed on reconnect: %s", esp_err_to_name(err));
      radio_sleeping_.store(true, std::memory_order_release);
      schedule_reconnect(apply_jitter_ms(config_.reconnect_dormant_ms, 10u));
    }
    // WIFI_EVENT_STA_START will trigger esp_wifi_connect().
  } else {
    ESP_LOGD(TAG, "Wi-Fi reconnect attempt #%u.", next_attempt);
    if (esp_err_t err = esp_wifi_connect(); err != ESP_OK) {
      ESP_LOGW(TAG, "esp_wifi_connect() failed on reconnect: %s", esp_err_to_name(err));
      schedule_reconnect(
          compute_active_backoff_ms(config_, retry_count_.load(std::memory_order_relaxed)));
    }
  }
}

void WifiSta::reset() {
  if (initialized_.exchange(false, std::memory_order_acq_rel)) {
    // 1. Deafen the events immediately to prevent auto-reconnect loops
    if (wifi_handler_)
      esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_handler_);
    if (ip_handler_)
      esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, ip_handler_);
    wifi_handler_ = nullptr;
    ip_handler_ = nullptr;

    reset_reconnect_state();
    provisioning_ = false;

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
  if (!initialized_.load(std::memory_order_acquire)) return ESP_ERR_INVALID_STATE;
  manual_disconnect_.store(true, std::memory_order_release);
  disconnect_pending_.store(false, std::memory_order_release);
  cancel_reconnect_timer();
  if (radio_sleeping_.load(std::memory_order_acquire)) {
    return ESP_OK;
  }
  return esp_wifi_disconnect();
}

EspResult<> WifiSta::reconnect() {
  if (!initialized_.load(std::memory_order_acquire)) return ESP_ERR_INVALID_STATE;
  manual_disconnect_.store(false, std::memory_order_release);
  disconnect_pending_.store(false, std::memory_order_release);
  cancel_reconnect_timer();
  retry_count_.store(0, std::memory_order_release);
  in_dormant_.store(false, std::memory_order_release);
  last_logged_reason_.store(0, std::memory_order_release);
  if (radio_sleeping_.exchange(false, std::memory_order_acq_rel)) {
    esp_err_t err = esp_wifi_start();
    if (err != ESP_OK) {
      radio_sleeping_.store(true, std::memory_order_release);
    }
    return err;
  }
  return esp_wifi_connect();
}

EspResult<> WifiSta::set_max_tx_power_dbm(int8_t dbm) {
  if (!initialized_.load(std::memory_order_acquire)) return ESP_ERR_INVALID_STATE;
  const int8_t clamped_dbm = std::clamp<int8_t>(dbm, 2, 20);
  return esp_wifi_set_max_tx_power(static_cast<int8_t>(clamped_dbm * 4));
}

EspResult<int8_t> WifiSta::get_rssi() const {
  if (!initialized_.load(std::memory_order_acquire)) return ESP_ERR_INVALID_STATE;
  int rssi = 0;
  if (esp_err_t err = esp_wifi_sta_get_rssi(&rssi); err != ESP_OK) {
    return err;
  }
  return static_cast<int8_t>(std::clamp(rssi, -127, 0));
}

void WifiSta::update_adaptive_tx_power() {
  if (!initialized_.load(std::memory_order_acquire) || !config_.adaptive_tx_power) return;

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
      const uint16_t retries = instance->retry_count_.load(std::memory_order_relaxed);
      if (retries == 0) {
        ESP_LOGI(TAG, "Driver started. Connecting...");
      } else {
        ESP_LOGD(TAG, "Driver started for reconnect attempt #%u.",
                 static_cast<unsigned>(retries) + 1u);
      }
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

    const bool was_connected = instance->connected_.exchange(false, std::memory_order_acq_rel);
    if (was_connected && instance->config_.on_disconnected) {
      instance->config_.on_disconnected(instance->config_.ctx);
    }

    if (instance->manual_disconnect_.load(std::memory_order_acquire) ||
        instance->radio_sleeping_.load(std::memory_order_acquire)) {
      if (was_connected) {
        ESP_LOGI(TAG, "Disconnected from AP (%s=%u).", disconnect_reason_name(reason), reason);
      }
    } else if (instance->config_.auto_reconnect) {
      instance->pending_disconnect_reason_.store(reason, std::memory_order_relaxed);
      instance->pending_disconnect_was_connected_.store(was_connected, std::memory_order_relaxed);
      instance->disconnect_pending_.store(true, std::memory_order_release);
      if (instance->config_.loop) {
        instance->config_.loop->push<&WifiSta::on_disconnected_loop>(instance);
      } else {
        if (was_connected || instance->retry_count_.load(std::memory_order_relaxed) == 0) {
          ESP_LOGW(TAG, "%s (%s=%u); reconnecting.",
                   was_connected ? "Disconnected from AP" : "Could not connect to AP",
                   disconnect_reason_name(reason), reason);
        }
        esp_wifi_connect();
      }
    } else {
      ESP_LOGW(TAG, "%s (%s=%u).",
               was_connected ? "Disconnected from AP" : "Could not connect to AP",
               disconnect_reason_name(reason), reason);
    }
  } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
    ip_event_got_ip_t* event = static_cast<ip_event_got_ip_t*>(event_data);
    ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));

    instance->connected_.store(true, std::memory_order_release);
    instance->disconnect_pending_.store(false, std::memory_order_release);
    instance->radio_sleeping_.store(false, std::memory_order_release);
    instance->retry_count_.store(0, std::memory_order_release);
    instance->in_dormant_.store(false, std::memory_order_release);
    instance->last_logged_reason_.store(0, std::memory_order_release);
    instance->cancel_reconnect_timer();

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
      instance->provisioning_ = false;
    }
  }
}

}  // namespace halpp