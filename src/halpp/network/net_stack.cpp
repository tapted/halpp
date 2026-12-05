#include "halpp/network/net_stack.hpp"

#include <esp_event.h>
#include <esp_netif.h>

static constexpr const char TAG[] = "halpp::NetStack";

namespace halpp {

EspResult<> NetStack::start(bool init_tcpip) {
  if (initialized_) return ESP_ERR_INVALID_STATE;
  if (init_tcpip) {
    if (EspError err = ensure_tcpip()) return err;
  }
  if (EspError err = esp_event_loop_create_default())
    return err.log(TAG, "esp_event_loop_create_default");
  initialized_ = true;
  return ESP_OK;
}

EspResult<> NetStack::ensure_tcpip() {
  if (tcpip_initialized_) return ESP_OK;
  if (EspError err = esp_netif_init()) return err.log(TAG, "esp_netif_init");
  tcpip_initialized_ = true;
  return ESP_OK;
}

void NetStack::reset() {
  if (initialized_) {
    esp_event_loop_delete_default();
    if (tcpip_initialized_) {
      esp_netif_deinit();
      tcpip_initialized_ = false;
    }
    initialized_ = false;
  }
}

}  // namespace halpp