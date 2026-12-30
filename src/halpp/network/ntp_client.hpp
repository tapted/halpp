/**
 * @file ntp_client.hpp
 * @brief RAII wrapper for ESP-IDF SNTP Time Synchronization
 */

#pragma once

#include <cstdint>
#include <ctime>
#include <sdkconfig.h>

#include "espbase/esp_result.hpp"

struct timeval;

namespace halpp {

struct NtpConfig {
  // Invoked on main_loop when synchronization completes (tv != nullptr) or times out (tv == nullptr).
  using SyncCallback = void (*)(struct timeval* tv, void* ctx);

  const char* server = "pool.ntp.org";
  const char* fallback_server = "time.cloudflare.com";
  bool server_from_dhcp =
#ifdef CONFIG_LWIP_DHCP_GET_NTP_SRV
      true;
#else
      false;
#endif
  // If false, call start() after acquiring a DHCP lease.
  bool auto_start = false;
  // If true, automatically tears down esp_netif_sntp on main_loop after the first sync
  // (or timeout), freeing the lwIP UDP PCB, timers, and SNTP storage from RAM.
  bool one_shot = false;
  // Optional timeout in milliseconds for one_shot mode (0 = no timeout).
  // On timeout, tears down SNTP and invokes on_sync(nullptr, ctx).
  uint32_t timeout_ms = 0;
  SyncCallback on_sync = nullptr;
  void* ctx = nullptr;
};

class NtpClient {
 public:
  using Config = NtpConfig;
  using SyncCallback = NtpConfig::SyncCallback;

  // Epoch threshold (2020-01-01 00:00:00 UTC) used to check whether the RTC holds a valid time.
  static constexpr time_t kMinValidEpoch = 1577836800;

  constexpr NtpClient() = default;
  ~NtpClient() { reset(); }

  // Must remain pinned in memory
  NtpClient(const NtpClient&) = delete;
  NtpClient& operator=(const NtpClient&) = delete;
  NtpClient(NtpClient&&) = delete;
  NtpClient& operator=(NtpClient&&) = delete;

  EspResult<> init(const Config& config = {});

  // Triggers synchronization when initialized with auto_start = false.
  // Must only be called after acquiring a DHCP lease.
  void start();
  void reset();
  bool is_initialized() const { return initialized_; }

  // Fire-and-forget one-shot sync requiring no caller-owned NtpClient instance.
  // Starts SNTP immediately (call after acquiring an IP), frees all SNTP RAM on main_loop
  // after the first sync (or timeout), and invokes config.on_sync(tv, config.ctx) on main_loop.
  static EspResult<> sync_once(Config config = {});
  static bool is_sync_pending();
  static void cancel_sync_once();

  // Returns true if the system RTC is past kMinValidEpoch.
  static bool is_time_synced();
  static void log_servers();

 private:
  static EspResult<> start_internal(const Config& config, NtpClient* owner);
  static void schedule_timeout();
  static void teardown_internal();
  static void sntp_sync_trampoline(struct timeval* tv);
  static void on_sync_main_loop(void* arg);
  static void on_timeout_main_loop(void* arg);

  bool initialized_ = false;
};

}  // namespace halpp