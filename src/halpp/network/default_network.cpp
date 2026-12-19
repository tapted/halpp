#include "halpp/network/default_network.hpp"

#include <ctime>

#if __has_include("network/ssid.h")
#include "network/ssid.h"
#endif

#ifdef WIFI_SSID
static constexpr const char* kDefaultWifiSsid = WIFI_SSID;
#else
static constexpr const char* kDefaultWifiSsid = nullptr;
#endif
#ifdef WIFI_PASS
static constexpr const char* kDefaultWifiPass = WIFI_PASS;
#else
static constexpr const char* kDefaultWifiPass = nullptr;
#endif
#ifndef TIMEZONE
#define TIMEZONE "AEST-10AEDT,M10.1.0,M4.1.0/3"
#endif

static constexpr char TAG[] = "DefaultNetwork";

DefaultNetwork::TimeSyncCallback DefaultNetwork::time_sync_callback = nullptr;

EspResult<void> DefaultNetwork::start() {
  // Configure standard C timezone rules
  setenv("TZ", TIMEZONE, 1);
  tzset();

  // Boot LwIP Stack
  if (EspError err = network_stack_.start()) {
    return err.log(TAG, "Failed to start Net Stack");
  }

  // Initialize NTP in a dormant state
  if (EspError err = ntp_.init({
          .server = "pool.ntp.org",
          .on_sync = &DefaultNetwork::on_time_synced,
      })) {
    err.log(TAG, "Failed to initialize SNTP");
    /* continue */
  }

  // Start async Wi-Fi init.
  wifi_.start({
      .ssid = kDefaultWifiSsid,
      .password = kDefaultWifiPass,
      .on_ready = &DefaultNetwork::on_qrcode_ready,
      .on_got_ip = &DefaultNetwork::on_network_ready,
      .on_disconnected = &DefaultNetwork::on_network_lost,
      .ctx = this,
  });
  return ESP_OK;
}

void DefaultNetwork::provision(const std::string&) {
  ESP_LOGW(TAG, "Provisioning required, but DefaultNetwork::provision() is not implemented.");
}

void DefaultNetwork::network_ready(const esp_netif_ip_info_t& ip_info) {
  ESP_LOGI(TAG, "Network is ready with IP: " IPSTR, IP2STR(&ip_info.ip));
}

void DefaultNetwork::network_lost() {
  ESP_LOGW(TAG, "Network connection lost");
}

// static
void DefaultNetwork::on_qrcode_ready(EspResult<std::string> qrcode, void* ctx) {
  DefaultNetwork* instance = static_cast<DefaultNetwork*>(ctx);
  if (qrcode) {
    if (qrcode->empty()) {
      ESP_LOGI(TAG, "Wi-Fi credentials already provisioned. No QR code needed.");
    } else {
      ESP_LOGI(TAG, "DPP provisioning QR code: %s", qrcode->c_str());
      instance->provision(*qrcode);
    }
  } else {
    qrcode.strip().log_error(TAG, "Failed to Initialize Wifi or setup DPP provisioning");
  }
}

// static
void DefaultNetwork::on_time_synced(struct timeval* tv, void* /*ctx*/) {
  if (!tv) return;
  // This executes on main_loop after the NTP response arrives.
  // The system clock (gettimeofday) has ALREADY been updated when this fires.

  time_t now;
  struct tm timeinfo;
  time(&now);
  localtime_r(&now, &timeinfo);

  char strftime_buf[64];
  strftime(strftime_buf, sizeof(strftime_buf), "%c", &timeinfo);
  ESP_LOGI("NTP", "Sync: %s", strftime_buf);
  if (time_sync_callback) {
    time_sync_callback(tv);
  }
  // halpp::NtpClient::log_servers();
}