#pragma once

#include <atomic>
#include <cstdint>
#include <esp_event_base.h>
#include <esp_netif_types.h>
#include <string>

#include "espbase/esp_result.hpp"
#include "espbase/main_loop.hpp"

namespace halpp {

// The Wi-Fi Station Config.
struct WifiConfig {
  const char* ssid = nullptr;
  const char* password = nullptr;
  bool auto_reconnect = true;
  // If true, will not use any previously stored credentials
  bool ignore_stored_credentials = false;
  // Max Wi-Fi TX power in dBm (0 = leave ESP-IDF default ~20 dBm; clamped to 2..20 dBm).
  int8_t max_tx_power_dbm = 0;
  // When true, steps TX power down after connecting if AP RSSI is strong, and automatically
  // restores ceiling power on WIFI_EVENT_STA_BSS_RSSI_LOW or disconnect.
  bool adaptive_tx_power = false;

  // With auto_reconnect, failed connects are retried on main_loop with exponential backoff and
  // jitter (1 s doubling up to 60 s). If true, the radio is stopped (esp_wifi_stop) between
  // attempts to save power; otherwise it stays on.
  bool radio_off_between_retries = false;

  // Decoupled Event Callbacks
  void (*on_ready)(EspResult<std::string> qrcode, void* ctx) = nullptr;
  void (*on_got_ip)(const esp_netif_ip_info_t& ip_info, void* ctx) = nullptr;
  void (*on_disconnected)(void* ctx) = nullptr;
  void* ctx = nullptr;  // Opaque pointer to the owning class
};

// The Wi-Fi Station Handle
class WifiSta {
 public:
  constexpr WifiSta() = default;
  ~WifiSta() { reset(); }

  // Spawns a task on core 0 to initialize the Wi-Fi stack and connect to the network. The on_ready
  // callback is invoked when the network is ready (or if an error occurs).
  // ESP_OK with empty string indicates success (no provisioning needed).
  // ESP_OK with a string indicates provisioning is needed, and the string is a QR code to display.
  // Otherwise an error.
  void start(const WifiConfig& config);
  void reset();

  // disconnect() and reconnect() must be called on main_loop (they share state with the retry
  // logic). reconnect() also resets the backoff and restarts a stopped radio immediately.
  EspResult<> disconnect();
  EspResult<> reconnect();
  EspResult<> set_max_tx_power_dbm(int8_t dbm);
  EspResult<int8_t> get_rssi() const;
  void update_adaptive_tx_power();

  bool is_provisioning() const { return provisioning_.load(); }
  bool is_connected() const { return connected_.load(); }

 private:
  WifiSta(const WifiSta&) = delete;
  WifiSta& operator=(const WifiSta&) = delete;
  WifiSta(WifiSta&&) = delete;
  WifiSta& operator=(WifiSta&&) = delete;

  esp_netif_t* netif_sta_ = nullptr;
  esp_event_handler_instance_t wifi_handler_ = nullptr;
  esp_event_handler_instance_t ip_handler_ = nullptr;

  WifiConfig config_;
  // Shared between the sys_evt task and main_loop (plain loads/stores only).
  std::atomic<bool> initialized_{false};
  std::atomic<bool> provisioning_{false};
  std::atomic<bool> connected_{false};
  std::atomic<uint8_t> last_reason_{0};  // Last disconnect reason, handed to main_loop.

  // Auto-reconnect state, owned by main_loop.
  bool manual_disconnect_ = false;
  bool radio_off_ = false;
  uint8_t retries_ = 0;  // Saturating.
  MainLoopBase::DelayedHandle retry_timer_{};

  EspResult<std::string> perform_background_init();
  void clear_retry_state();
  bool schedule_retry();
  void on_disconnected_loop();
  void on_got_ip_loop();
  void on_retry_timer();

  // Static trampoline to route C-events back to the C++ object instance
  static void event_trampoline(void* arg, esp_event_base_t event_base, int32_t event_id,
                               void* event_data);
};

}  // namespace halpp