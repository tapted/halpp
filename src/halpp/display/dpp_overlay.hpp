#pragma once

#include <atomic>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "halpp/system/power_management.hpp"

typedef struct _lv_obj_t lv_obj_t;

namespace halpp::display {

struct DppOverlayConfig {
  int32_t qr_size = 180;
  const char* hint_text = "Android 10+ ->\nNetwork details ->\nAdd device";
  bool show_dismiss_button = true;
  void (*on_dismissed)(void* ctx) = nullptr;
  void* ctx = nullptr;
};

// Reusable LVGL overlay for Wi-Fi Easy Connect (DPP) QR provisioning.
// Renders on lv_layer_top(), keeps the screen awake while shown, and can be
// shown/dismissed safely from any task (dispatches UI work onto main_loop).
class DppOverlay {
 public:
  constexpr DppOverlay() = default;
  ~DppOverlay();

  DppOverlay(const DppOverlay&) = delete;
  DppOverlay& operator=(const DppOverlay&) = delete;
  DppOverlay(DppOverlay&&) = delete;
  DppOverlay& operator=(DppOverlay&&) = delete;

  void show(std::string qr_uri, const DppOverlayConfig& config = {});
  void dismiss();
  bool is_visible() const { return visible_.load(std::memory_order_acquire); }

 private:
  void show_on_main_loop(std::string_view uri, const DppOverlayConfig& config);
  void dismiss_on_main_loop();
  void handle_dismiss_clicked();

  lv_obj_t* backdrop_ = nullptr;
  void (*on_dismissed_)(void* ctx) = nullptr;
  void* ctx_ = nullptr;
  std::optional<halpp::ScopedPowerDisable> power_lock_;
  std::atomic<bool> visible_{false};
};

}  // namespace halpp::display
