#include "halpp/network/ntp_client.hpp"

#include <atomic>
#include <cstdint>
#include <ctime>
#include <esp_log.h>
#include <esp_netif_sntp.h>
#include <esp_sntp.h>
#include <sys/time.h>

#include "espbase/main_loop.hpp"

namespace halpp {
namespace {

static constexpr char TAG[] = "NTP";

struct ActiveState {
  NtpClient* owner = nullptr;  // nullptr for static sync_once()
  NtpClient::SyncCallback on_sync = nullptr;
  void* ctx = nullptr;
  bool one_shot = false;
  uint32_t timeout_ms = 0;
  std::atomic<bool> active{false};
  std::atomic<bool> pending{false};
  std::atomic<bool> sync_dispatched{false};
  std::atomic<uint32_t> generation{0};
  struct timeval synced_tv{};
  MainLoopBase::DelayedHandle timeout_handle{};
};

ActiveState s_state;

}  // namespace

void NtpClient::schedule_timeout() {
  if (!s_state.one_shot || s_state.timeout_ms == 0) return;
  const uint32_t gen = s_state.generation.load(std::memory_order_acquire);
  s_state.timeout_handle = main_loop.post_delayed_func(
      s_state.timeout_ms, &NtpClient::on_timeout_main_loop,
      reinterpret_cast<void*>(static_cast<uintptr_t>(gen)));
}

EspResult<> NtpClient::start_internal(const Config& config, NtpClient* owner) {
  if (s_state.active.load(std::memory_order_acquire)) {
    return ESP_ERR_INVALID_STATE;
  }

  esp_sntp_config_t sntp_cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG(config.server);
  sntp_cfg.wait_for_sync = false;  // Avoid allocating an unused sync semaphore
  sntp_cfg.start = config.auto_start;
  sntp_cfg.server_from_dhcp = config.server_from_dhcp;
  sntp_cfg.sync_cb = &NtpClient::sntp_sync_trampoline;

  // Populate fallback servers and preserve them after DHCP Option 42 overwrites slot 0.
  size_t server_count = 0;
  if (config.server) {
    sntp_cfg.servers[server_count++] = config.server;
  }
#if CONFIG_LWIP_SNTP_MAX_SERVERS >= 2
  if (config.server_from_dhcp) {
    // Reserve slot 0 for DHCP Option 42; restore static servers starting at slot 1 on GOT_IP.
    constexpr size_t kStaticSlots = CONFIG_LWIP_SNTP_MAX_SERVERS - 1;
    if (config.fallback_server && server_count < kStaticSlots) {
      sntp_cfg.servers[server_count++] = config.fallback_server;
    }
    sntp_cfg.renew_servers_after_new_IP = (server_count > 0);
    sntp_cfg.index_of_first_server = 1;
  } else if (config.fallback_server && server_count < CONFIG_LWIP_SNTP_MAX_SERVERS) {
    sntp_cfg.servers[server_count++] = config.fallback_server;
  }
#else
  if (config.server_from_dhcp) {
    ESP_LOGW(TAG,
             "CONFIG_LWIP_SNTP_MAX_SERVERS=1 with server_from_dhcp=true: DHCP Option 42 will "
             "overwrite '%s' with no fallback; set CONFIG_LWIP_SNTP_MAX_SERVERS>=2",
             config.server ? config.server : "");
  }
#endif
  sntp_cfg.num_of_servers = server_count;

  s_state.generation.fetch_add(1, std::memory_order_acq_rel);
  s_state.owner = owner;
  s_state.on_sync = config.on_sync;
  s_state.ctx = config.ctx;
  s_state.one_shot = config.one_shot;
  s_state.timeout_ms = config.timeout_ms;
  s_state.sync_dispatched.store(false, std::memory_order_release);
  s_state.pending.store(config.one_shot, std::memory_order_release);
  s_state.active.store(true, std::memory_order_release);

  if (esp_err_t err = esp_netif_sntp_init(&sntp_cfg)) {
    s_state.active.store(false, std::memory_order_release);
    s_state.pending.store(false, std::memory_order_release);
    s_state.owner = nullptr;
    s_state.on_sync = nullptr;
    s_state.ctx = nullptr;
    s_state.generation.fetch_add(1, std::memory_order_acq_rel);
    return err;
  }

  if (config.auto_start) {
    schedule_timeout();
  }
  return ESP_OK;
}

void NtpClient::teardown_internal() {
  if (!s_state.active.exchange(false, std::memory_order_acq_rel)) {
    return;
  }

  s_state.generation.fetch_add(1, std::memory_order_acq_rel);
  s_state.sync_dispatched.store(true, std::memory_order_release);
  s_state.pending.store(false, std::memory_order_release);
  if (s_state.timeout_handle) {
    main_loop.cancel_delayed(s_state.timeout_handle);
    s_state.timeout_handle = {};
  }
  if (s_state.owner) {
    s_state.owner->initialized_ = false;
    s_state.owner = nullptr;
  }
  s_state.on_sync = nullptr;
  s_state.ctx = nullptr;

  // Must run outside the lwIP TCPIP thread (deinit uses esp_netif_tcpip_exec).
  esp_netif_sntp_deinit();
}

// static (runs on lwIP TCPIP thread)
void NtpClient::sntp_sync_trampoline(struct timeval* tv) {
  if (!s_state.active.load(std::memory_order_acquire)) return;
  if (s_state.sync_dispatched.exchange(true, std::memory_order_acq_rel)) return;

  s_state.synced_tv = tv ? *tv : timeval{};
  const uint32_t gen = s_state.generation.load(std::memory_order_acquire);
  main_loop.push_func(&NtpClient::on_sync_main_loop,
                      reinterpret_cast<void*>(static_cast<uintptr_t>(gen)));
}

// static (runs on main_loop)
void NtpClient::on_sync_main_loop(void* arg) {
  const uint32_t gen = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg));
  if (!s_state.active.load(std::memory_order_acquire) ||
      s_state.generation.load(std::memory_order_acquire) != gen) {
    return;
  }

  const SyncCallback cb = s_state.on_sync;
  void* const ctx = s_state.ctx;
  struct timeval tv = s_state.synced_tv;
  const bool one_shot = s_state.one_shot;

  if (one_shot) {
    teardown_internal();
  } else {
    s_state.sync_dispatched.store(false, std::memory_order_release);
  }

  if (cb) {
    cb(&tv, ctx);
  }
}

// static (runs on main_loop)
void NtpClient::on_timeout_main_loop(void* arg) {
  const uint32_t gen = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg));
  if (!s_state.active.load(std::memory_order_acquire) ||
      s_state.generation.load(std::memory_order_acquire) != gen) {
    return;
  }
  if (s_state.sync_dispatched.exchange(true, std::memory_order_acq_rel)) {
    return;  // Sync already completed before timeout was processed
  }

  const SyncCallback cb = s_state.on_sync;
  void* const ctx = s_state.ctx;

  ESP_LOGW(TAG, "One-shot NTP sync timed out after %lu ms; freeing SNTP client",
           static_cast<unsigned long>(s_state.timeout_ms));
  teardown_internal();

  if (cb) {
    cb(nullptr, ctx);
  }
}

EspResult<> NtpClient::init(const Config& config) {
  if (initialized_) return ESP_ERR_INVALID_STATE;
  if (EspError err = start_internal(config, this)) {
    return err;
  }
  initialized_ = true;
  return ESP_OK;
}

void NtpClient::start() {
  if (initialized_) {
    esp_netif_sntp_start();
    log_servers();
    schedule_timeout();
  }
}

void NtpClient::reset() {
  if (initialized_) {
    teardown_internal();
  }
}

// static
EspResult<> NtpClient::sync_once(Config config) {
  config.auto_start = true;
  config.one_shot = true;
  return start_internal(config, nullptr);
}

// static
bool NtpClient::is_sync_pending() { return s_state.pending.load(std::memory_order_acquire); }

// static
void NtpClient::cancel_sync_once() {
  if (s_state.active.load(std::memory_order_acquire) && s_state.owner == nullptr) {
    teardown_internal();
  }
}

// static
bool NtpClient::is_time_synced() { return std::time(nullptr) >= kMinValidEpoch; }

// static
void NtpClient::log_servers() {
  constexpr uint8_t max_servers = CONFIG_LWIP_SNTP_MAX_SERVERS;

  ESP_LOGI(TAG, "Active SNTP Servers:");
  for (uint8_t i = 0; i < max_servers; ++i) {
    const char* name = esp_sntp_getservername(i);
    const ip_addr_t* ip = esp_sntp_getserver(i);

    if (name) {
      ESP_LOGI(TAG, "  [%d] Hostname: %s (Configured Fallback)", i, name);
    } else if (ip && !ip_addr_isany(ip)) {
      // ipaddr_ntoa safely converts the lwIP IP struct to a human-readable string
      ESP_LOGI(TAG, "  [%d] IP Address: %s (Provided by DHCP)", i, ipaddr_ntoa(ip));
    } else {
      ESP_LOGI(TAG, "  [%d] <Empty slot>", i);
      break;
    }
  }
}

}  // namespace halpp