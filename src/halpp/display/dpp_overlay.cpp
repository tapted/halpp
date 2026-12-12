#include "halpp/display/dpp_overlay.hpp"

#include <esp_log.h>
#include <lvgl.h>
#include <memory>

#include "espbase/main_loop.hpp"
#include "halpp/display/display.hpp"

namespace halpp::display {

namespace {
constexpr char TAG[] = "DppOverlay";

struct PendingShow {
  DppOverlay* overlay;
  std::string uri;
  DppOverlayConfig config;
};
}  // namespace

DppOverlay::~DppOverlay() {
  if (main_loop.is_executing_this_task()) {
    dismiss_on_main_loop();
  }
}

void DppOverlay::show(std::string qr_uri, const DppOverlayConfig& config) {
  if (qr_uri.empty()) return;
  if (main_loop.is_executing_this_task()) {
    show_on_main_loop(qr_uri, config);
    return;
  }

  auto* pending = new PendingShow{this, std::move(qr_uri), config};
  const bool queued = main_loop.push_func(
      [](void* arg) {
        std::unique_ptr<PendingShow> req(static_cast<PendingShow*>(arg));
        req->overlay->show_on_main_loop(req->uri, req->config);
      },
      pending);
  if (!queued) {
    delete pending;
    ESP_LOGE(TAG, "Failed to queue DPP overlay show onto main_loop");
  }
}

void DppOverlay::dismiss() {
  if (main_loop.is_executing_this_task()) {
    dismiss_on_main_loop();
  } else {
    main_loop.push<&DppOverlay::dismiss_on_main_loop>(this);
  }
}

void DppOverlay::show_on_main_loop(std::string_view uri, const DppOverlayConfig& cfg) {
  if (uri.empty()) return;

  on_dismissed_ = cfg.on_dismissed;
  ctx_ = cfg.ctx;

  halpp::wake_up_screen();
  if (!power_lock_) {
    power_lock_.emplace(halpp::PowerLock::PreventScreenFade);
  }

  halpp::Display::Guard lock;
  if (backdrop_) {
    lv_obj_delete(backdrop_);
    backdrop_ = nullptr;
  }

  lv_obj_t* backdrop = lv_obj_create(lv_layer_top());
  lv_obj_remove_style_all(backdrop);
  lv_obj_set_size(backdrop, lv_pct(100), lv_pct(100));
  lv_obj_set_style_bg_color(backdrop, lv_color_hex(0x000000), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(backdrop, LV_OPA_80, LV_PART_MAIN);
  lv_obj_add_flag(backdrop, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_remove_flag(backdrop, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_add_event_cb(
      backdrop,
      [](lv_event_t* e) {
        auto* self = static_cast<DppOverlay*>(lv_event_get_user_data(e));
        self->backdrop_ = nullptr;
        self->visible_.store(false, std::memory_order_release);
      },
      LV_EVENT_DELETE, this);

  lv_obj_t* card = lv_obj_create(backdrop);
  lv_obj_set_size(card, lv_pct(86), LV_SIZE_CONTENT);
  lv_obj_set_layout(card, LV_LAYOUT_FLEX);
  lv_obj_set_flex_flow(card, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_flex_align(card, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_all(card, 14, LV_PART_MAIN);
  lv_obj_set_style_pad_row(card, 10, LV_PART_MAIN);
  lv_obj_set_style_radius(card, 16, LV_PART_MAIN);
  lv_obj_set_style_bg_color(card, lv_color_hex(0x1E1E1E), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(card, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_border_width(card, 1, LV_PART_MAIN);
  lv_obj_set_style_border_color(card, lv_color_hex(0x444444), LV_PART_MAIN);
  lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_center(card);

#if LV_USE_QRCODE
  lv_obj_t* qr = lv_qrcode_create(card);
  lv_qrcode_set_size(qr, cfg.qr_size);
  lv_qrcode_set_dark_color(qr, lv_color_hex(0x000000));
  lv_qrcode_set_light_color(qr, lv_color_hex(0xFFFFFF));
  // Add a white quiet zone around the QR code for reliable scanning on dark cards.
  lv_obj_set_style_border_color(qr, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
  lv_obj_set_style_border_width(qr, 6, LV_PART_MAIN);
  lv_qrcode_update(qr, uri.data(), uri.length());
#else
  ESP_LOGW(TAG, "LV_USE_QRCODE is disabled; cannot render DPP QR code");
  lv_obj_t* fallback = lv_label_create(card);
  lv_label_set_text(fallback, "QR unavailable\n(enable LV_USE_QRCODE)");
  lv_obj_set_style_text_color(fallback, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
  lv_obj_set_style_text_align(fallback, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
#endif

  if (cfg.hint_text && cfg.hint_text[0] != '\0') {
    lv_obj_t* hint_label = lv_label_create(card);
    lv_label_set_text(hint_label, cfg.hint_text);
    lv_obj_set_style_text_color(hint_label, lv_color_hex(0xE0E0E0), LV_PART_MAIN);
    lv_obj_set_style_text_align(hint_label, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
  }

  if (cfg.show_dismiss_button) {
    lv_obj_t* dismiss_btn = lv_button_create(card);
    lv_obj_set_style_bg_color(dismiss_btn, lv_color_hex(0x3A3A3A), LV_PART_MAIN);
    lv_obj_set_style_pad_hor(dismiss_btn, 18, LV_PART_MAIN);
    lv_obj_set_style_pad_ver(dismiss_btn, 6, LV_PART_MAIN);
    lv_obj_add_event_cb(
        dismiss_btn,
        [](lv_event_t* e) {
          static_cast<DppOverlay*>(lv_event_get_user_data(e))->handle_dismiss_clicked();
        },
        LV_EVENT_CLICKED, this);

    lv_obj_t* btn_label = lv_label_create(dismiss_btn);
    lv_label_set_text(btn_label, "Dismiss");
    lv_obj_set_style_text_color(btn_label, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_center(btn_label);
  }

  backdrop_ = backdrop;
  visible_.store(true, std::memory_order_release);
  ESP_LOGI(TAG, "Showing DPP provisioning QR overlay");
}

void DppOverlay::dismiss_on_main_loop() {
  {
    halpp::Display::Guard lock;
    if (backdrop_) {
      lv_obj_delete(backdrop_);
      backdrop_ = nullptr;
      visible_.store(false, std::memory_order_release);
      ESP_LOGI(TAG, "Dismissed DPP provisioning QR overlay");
    }
  }
  power_lock_.reset();
}

void DppOverlay::handle_dismiss_clicked() {
  auto cb = on_dismissed_;
  auto* ctx = ctx_;
  // Defer widget deletion out of the LVGL click callback onto main_loop.
  main_loop.push<&DppOverlay::dismiss_on_main_loop>(this);
  if (cb) {
    cb(ctx);
  }
}

}  // namespace halpp::display
