#include "halpp/display/jd79660.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_attr.h>
#include <esp_lcd_panel_io.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lvgl.h>

#include "halpp/config.hpp"
#include "halpp/display/spi_init.hpp"
#include "halpp/system/board_power.hpp"

static constexpr char TAG[] = "halpp::Jd79660";

// Persists the last physically committed 2-bpp framebuffer hash across ESP32 deep sleep
// (automatically zeroed on cold boot / chip reset so power-on always refreshes).
static RTC_DATA_ATTR uint32_t s_rtc_committed_hash = 0;
static RTC_DATA_ATTR bool s_rtc_has_committed = false;

namespace halpp {
namespace {

struct Rgb {
  int r;
  int g;
  int b;
};

// Palette RGB approximations corresponding to EpdColor {Black, White, Yellow, Red}.
constexpr std::array<Rgb, 4> kPaletteRgb = {{
    {0, 0, 0},        // EpdColor::Black
    {255, 255, 255},  // EpdColor::White
    {255, 230, 0},    // EpdColor::Yellow
    {220, 20, 20},    // EpdColor::Red
}};

constexpr void unpack_rgb565(uint16_t px, uint8_t& r, uint8_t& g, uint8_t& b) {
  const uint8_t r5 = static_cast<uint8_t>((px >> 11) & 0x1F);
  const uint8_t g6 = static_cast<uint8_t>((px >> 5) & 0x3F);
  const uint8_t b5 = static_cast<uint8_t>(px & 0x1F);
  r = static_cast<uint8_t>((r5 << 3) | (r5 >> 2));
  g = static_cast<uint8_t>((g6 << 2) | (g6 >> 4));
  b = static_cast<uint8_t>((b5 << 3) | (b5 >> 2));
}

void set_pin_output_level(gpio_num_t pin, int level) {
  if (pin == GPIO_NUM_NC) return;
  gpio_reset_pin(pin);
  gpio_set_direction(pin, GPIO_MODE_OUTPUT);
  gpio_set_level(pin, level);
}

}  // namespace

// static
EpdColor Jd79660::quantize_rgb888(uint8_t r, uint8_t g, uint8_t b) {
  const uint8_t max_c = std::max({r, g, b});
  const uint8_t min_c = std::min({r, g, b});
  // Neutral/near-neutral tones (including anti-aliased LVGL font edges) snap purely to
  // Black/White so gray pixels never pick up yellow or red fringes.
  if (static_cast<uint8_t>(max_c - min_c) < 48) {
    const int luma = (2 * static_cast<int>(r) + 4 * static_cast<int>(g) + static_cast<int>(b)) / 7;
    return (luma >= 128) ? EpdColor::White : EpdColor::Black;
  }

  int best_idx = 0;
  int best_dist = 0x7FFFFFFF;
  for (int i = 0; i < 4; ++i) {
    const int dr = static_cast<int>(r) - kPaletteRgb[i].r;
    const int dg = static_cast<int>(g) - kPaletteRgb[i].g;
    const int db = static_cast<int>(b) - kPaletteRgb[i].b;
    const int dist = 2 * dr * dr + 4 * dg * dg + 3 * db * db;
    if (dist < best_dist) {
      best_dist = dist;
      best_idx = i;
    }
  }
  return static_cast<EpdColor>(best_idx);
}

// static
EpdColor Jd79660::quantize_rgb565(uint16_t rgb565) {
  uint8_t r = 0, g = 0, b = 0;
  unpack_rgb565(rgb565, r, g, b);
  return quantize_rgb888(r, g, b);
}

// static
uint32_t Jd79660::hash_buffer(std::span<const uint8_t> buf, uint8_t panel_cfg_tag) {
  uint32_t hash = 2166136261U;
  for (uint8_t b : buf) {
    hash ^= b;
    hash *= 16777619U;
  }
  if (panel_cfg_tag != 0) {
    hash ^= panel_cfg_tag;
    hash *= 16777619U;
  }
  return hash;
}

// static
uint8_t Jd79660::pack_panel_cfg_tag(const CommitOptions& opts) {
  // Tag is 0 for the panel's default configuration (mirror_x=false, mirror_y=false,
  // border=White) so default RTC hashes remain identical to plain framebuffer hashes.
  const uint8_t border_xor =
      static_cast<uint8_t>(opts.border) ^ static_cast<uint8_t>(EpdBorder::White);
  return static_cast<uint8_t>((opts.mirror_x ? 0x01U : 0x00U) | (opts.mirror_y ? 0x02U : 0x00U) |
                              (border_xor << 2));
}

// static
IRAM_ATTR void Jd79660::on_busy_irq(void* arg) {
  Jd79660* self = static_cast<Jd79660*>(arg);
  if (!self || !self->busy_sem_) return;
  BaseType_t need_yield = pdFALSE;
  xSemaphoreGiveFromISR(self->busy_sem_, &need_yield);
  if (need_yield == pdTRUE) {
    portYIELD_FROM_ISR();
  }
}

bool Jd79660::is_panel_idle() const {
  if constexpr (config::Display::PIN_BUSY == GPIO_NUM_NC) {
    return true;
  } else {
    const int level = gpio_get_level(config::Display::PIN_BUSY);
    return config::Display::BUSY_ACTIVE_LOW ? (level != 0) : (level == 0);
  }
}

EspResult<> Jd79660::begin() {
  if (initialized_) return ESP_OK;

  if (config_.width == 0 || config_.height == 0) {
    config_.width = config::Display::WIDTH;
    config_.height = config::Display::HEIGHT;
    config_.bits_per_pixel = config::Display::BITS_PER_PIXEL;
  }

  stride_bytes_ = (config_.width + 3U) / 4U;
  const size_t fb_bytes = stride_bytes_ * config_.height;

  constexpr uint32_t staging_caps =
      config::lvgl::USE_PSRAM_BUFFER ? MALLOC_CAP_SPIRAM : MALLOC_CAP_DEFAULT;
  if (!staging_fb_.allocate(fb_bytes, staging_caps) ||
      !pending_fb_.allocate(fb_bytes, staging_caps) ||
      !inflight_fb_.allocate(fb_bytes, staging_caps) ||
      !committed_fb_.allocate(fb_bytes, staging_caps) ||
      !tx_fb_.allocate(fb_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL)) {
    ESP_LOGE(TAG, "Failed to allocate %u-byte 2-bpp framebuffers", static_cast<unsigned>(fb_bytes));
    return ESP_ERR_NO_MEM;
  }
  fill_framebuffer(EpdColor::White);

  if (!busy_sem_) {
    busy_sem_ = xSemaphoreCreateBinary();
    if (!busy_sem_) return ESP_ERR_NO_MEM;
  }
  if (!worker_sem_) {
    worker_sem_ = xSemaphoreCreateBinary();
    if (!worker_sem_) return ESP_ERR_NO_MEM;
  }
  if (!state_events_) {
    state_events_ = xEventGroupCreate();
    if (!state_events_) return ESP_ERR_NO_MEM;
    xEventGroupSetBits(state_events_, kIdleBit);
  }

  // Restore last physically committed frame hash across deep sleep.
  {
    std::lock_guard lock(commit_mtx_);
    mirror_x_ = config::Display::MIRROR_X;
    mirror_y_ = config::Display::MIRROR_Y;
    border_ = EpdBorder::White;
    pll_rate_ = EpdPllRate::Dynamic;
    partial_mode_ = EpdPartialMode::Auto;
    partial_window_ = {};
    fast_temp_code_ = 0x5D;
    last_committed_hash_ = s_rtc_committed_hash;
    last_commit_ms_ = 0;
    has_committed_ = s_rtc_has_committed;
    has_committed_fb_ = false;
    last_committed_cfg_tag_ = 0;
    has_pending_ = false;
    committing_ = false;
    worker_stop_ = false;
    last_commit_result_ = ESP_OK;
  }

  // Ensure direct-transfer semaphore exists for commit() DMA waits.
  begin_direct();

  // Park the panel unpowered with isolated pins until the first commit() so waking from deep
  // sleep without needing a display update spends zero power on the e-Paper rail.
  power_off_panel();

  initialized_ = true;
  ESP_LOGI(TAG, "JD79660 initialized (%ux%u, %u B 2-bpp, rtc_hash=%s 0x%08lx)", config_.width,
           config_.height, static_cast<unsigned>(fb_bytes), has_committed_ ? "valid" : "none",
           static_cast<unsigned long>(last_committed_hash_));
  return ESP_OK;
}

EspResult<> Jd79660::ensure_worker_started() {
  if (worker_task_) return ESP_OK;
  if (!worker_sem_ || !state_events_) return ESP_ERR_INVALID_STATE;

  xEventGroupClearBits(state_events_, kStoppedBit);
  xEventGroupSetBits(state_events_, kIdleBit);

  BaseType_t ok = xTaskCreatePinnedToCore(&Jd79660::worker_entry, "epd_commit", 4096, this, 2,
                                          &worker_task_, tskNO_AFFINITY);
  if (ok != pdPASS) {
    worker_task_ = nullptr;
    ESP_LOGE(TAG, "Failed to create epd_commit worker task");
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

void Jd79660::stop_worker() {
  if (!worker_task_) return;
  {
    std::lock_guard lock(commit_mtx_);
    // Drop any unstarted pending frame, let an in-flight panel refresh finish POF+DSLP safely.
    has_pending_ = false;
    worker_stop_ = true;
  }
  if (worker_sem_) xSemaphoreGive(worker_sem_);
  if (state_events_) {
    xEventGroupWaitBits(state_events_, kStoppedBit, pdFALSE, pdTRUE, portMAX_DELAY);
  }
  worker_task_ = nullptr;
}

// static
void Jd79660::worker_entry(void* arg) {
  auto* self = static_cast<Jd79660*>(arg);
  self->worker_loop();
  if (self->state_events_) {
    xEventGroupSetBits(self->state_events_, kIdleBit | kStoppedBit);
  }
  vTaskDelete(nullptr);
}

std::optional<EpdPartialWindow> Jd79660::compute_diff_window(
    std::span<const uint8_t> old_fb, std::span<const uint8_t> new_fb) const {
  if (old_fb.size() != new_fb.size() || stride_bytes_ == 0 || config_.width == 0 ||
      config_.height == 0) {
    return std::nullopt;
  }

  size_t min_col = stride_bytes_;
  size_t max_col = 0;
  uint16_t min_y = config_.height;
  uint16_t max_y = 0;

  for (uint16_t y = 0; y < config_.height; ++y) {
    const uint8_t* old_row = old_fb.data() + static_cast<size_t>(y) * stride_bytes_;
    const uint8_t* new_row = new_fb.data() + static_cast<size_t>(y) * stride_bytes_;
    if (std::memcmp(old_row, new_row, stride_bytes_) == 0) continue;

    if (y < min_y) min_y = y;
    max_y = y;

    // Narrow from both ends; each byte covers 4 pixels (the R83H X alignment unit).
    size_t left = 0;
    while (left < stride_bytes_ && old_row[left] == new_row[left]) ++left;
    if (left < min_col) min_col = left;

    size_t right = stride_bytes_ - 1U;
    while (right > left && old_row[right] == new_row[right]) --right;
    if (right > max_col) max_col = right;
  }

  if (min_y >= config_.height || min_col >= stride_bytes_) {
    return std::nullopt;
  }

  // JD79660AA R83H requires VRED > VRST (at least 2 scanlines); HRED > HRST is already guaranteed
  // because a single 2-bpp byte spans 4 horizontal pixels.
  if (max_y == min_y) {
    if (max_y + 1U < config_.height) {
      ++max_y;
    } else if (min_y > 0U) {
      --min_y;
    }
  }

  const uint16_t x_start = static_cast<uint16_t>(min_col * 4U);
  const uint16_t x_end = static_cast<uint16_t>(std::min<uint32_t>(
      static_cast<uint32_t>(max_col) * 4U + 3U, static_cast<uint32_t>(config_.width - 1U)));

  return EpdPartialWindow{
      .x_start = x_start,
      .x_end = x_end,
      .y_start = min_y,
      .y_end = max_y,
      .enabled = (x_end > x_start && max_y > min_y),
  };
}

bool Jd79660::is_full_panel_window(const EpdPartialWindow& win) const {
  return win.x_start == 0 && win.y_start == 0 && win.x_end + 1U >= config_.width &&
         win.y_end + 1U >= config_.height;
}

void Jd79660::worker_loop() {
  for (;;) {
    xSemaphoreTake(worker_sem_, portMAX_DELAY);
    for (;;) {
      CommitOptions opts{};
      uint32_t hash = 0;
      bool force = false;
      {
        std::lock_guard lock(commit_mtx_);
        if (worker_stop_) {
          committing_ = false;
          has_pending_ = false;
          xEventGroupSetBits(state_events_, kIdleBit);
          return;
        }
        if (!has_pending_) {
          committing_ = false;
          xEventGroupSetBits(state_events_, kIdleBit);
          break;
        }
        force = pending_force_;
        opts = pending_opts_;
        hash = pending_hash_;
        has_pending_ = false;
        pending_force_ = false;

        if (!force && has_committed_ && hash == last_committed_hash_) {
          ESP_LOGI(TAG, "Framebuffer unchanged (hash=0x%08lx); skipping e-Paper refresh",
                   static_cast<unsigned long>(hash));
          last_commit_result_ = ESP_OK;
          continue;
        }

        std::memcpy(inflight_fb_.data(), pending_fb_.data(), inflight_fb_.size());
        committing_ = true;
      }

      const uint8_t cfg_tag = pack_panel_cfg_tag(opts);
      const bool cfg_changed = !has_committed_fb_ || (cfg_tag != last_committed_cfg_tag_);

      CommitOptions tx_opts = opts;
      bool skip_commit = false;
      if (opts.partial_mode == EpdPartialMode::Auto) {
        tx_opts.partial = {};
        if (!force && !cfg_changed && has_committed_fb_) {
          auto diff = compute_diff_window(committed_fb_.span(), inflight_fb_.span());
          if (!diff) {
            ESP_LOGI(TAG, "Auto-PTL diff empty; skipping e-Paper refresh");
            skip_commit = true;
          } else if (diff->enabled && !is_full_panel_window(*diff)) {
            tx_opts.partial = *diff;
            // Keep panel border Hi-Z during partial updates so the outer bezel does not flash.
            tx_opts.border = EpdBorder::Floating;
          }
        }
      } else if (opts.partial_mode == EpdPartialMode::Manual) {
        if (tx_opts.partial.enabled && is_full_panel_window(tx_opts.partial)) {
          tx_opts.partial = {};
        } else if (tx_opts.partial.enabled) {
          tx_opts.border = EpdBorder::Floating;
        }
      } else {
        tx_opts.partial = {};
      }

      EspResult<> res = ESP_OK;
      if (!skip_commit) {
        // Copy either the full frame or the compacted PTL sub-rectangle into DMA-capable tx_fb_.
        size_t tx_bytes = inflight_fb_.size();
        if (tx_opts.partial.enabled) {
          const size_t col_start = tx_opts.partial.x_start / 4U;
          const size_t col_bytes = (tx_opts.partial.x_end - tx_opts.partial.x_start + 1U) / 4U;
          size_t dst_off = 0;
          for (uint16_t y = tx_opts.partial.y_start; y <= tx_opts.partial.y_end; ++y) {
            const size_t src_off = static_cast<size_t>(y) * stride_bytes_ + col_start;
            std::memcpy(tx_fb_.data() + dst_off, inflight_fb_.data() + src_off, col_bytes);
            dst_off += col_bytes;
          }
          tx_bytes = dst_off;
        } else {
          std::memcpy(tx_fb_.data(), inflight_fb_.data(), tx_bytes);
        }

        // Physical panel cycle runs completely outside commit_mtx_ and Display::Guard.
        res = commit_buffer_blocking(tx_fb_.span().first(tx_bytes), tx_opts);
      }

      // Synchronize committed_fb_ with what is actually on the glass.
      uint32_t committed_hash = hash;
      bool committed_hash_valid = false;
      if (res && !skip_commit) {
        if (!tx_opts.partial.enabled) {
          std::memcpy(committed_fb_.data(), inflight_fb_.data(), committed_fb_.size());
          has_committed_fb_ = true;
          last_committed_cfg_tag_ = cfg_tag;
          committed_hash = hash;
          committed_hash_valid = true;
        } else if (has_committed_fb_) {
          const size_t col_start = tx_opts.partial.x_start / 4U;
          const size_t col_bytes = (tx_opts.partial.x_end - tx_opts.partial.x_start + 1U) / 4U;
          for (uint16_t y = tx_opts.partial.y_start; y <= tx_opts.partial.y_end; ++y) {
            const size_t off = static_cast<size_t>(y) * stride_bytes_ + col_start;
            std::memcpy(committed_fb_.data() + off, inflight_fb_.data() + off, col_bytes);
          }
          committed_hash = hash_buffer(committed_fb_.span(), last_committed_cfg_tag_);
          committed_hash_valid = true;
        }
      }

      {
        std::lock_guard lock(commit_mtx_);
        last_commit_result_ = res;
          if (res && committed_hash_valid) {
            last_committed_hash_ = committed_hash;
            has_committed_ = true;
            s_rtc_committed_hash = committed_hash;
            s_rtc_has_committed = true;
          }
          else if (!res) {
            res.log_error(TAG, "e-Paper commit failed");
          }
          committing_ = false;
          if (!has_pending_ && !worker_stop_) {
            xEventGroupSetBits(state_events_, kIdleBit);
            break;
          }
        }
      }
    }
  }

  EspResult<> Jd79660::reset() {
    stop_worker();
    power_off_panel();
    busy_irq_.reset();
    if (busy_sem_) {
      vSemaphoreDelete(busy_sem_);
      busy_sem_ = nullptr;
    }
    if (worker_sem_) {
      vSemaphoreDelete(worker_sem_);
      worker_sem_ = nullptr;
    }
    if (state_events_) {
      vEventGroupDelete(state_events_);
      state_events_ = nullptr;
    }
    staging_fb_.reset();
    pending_fb_.reset();
    inflight_fb_.reset();
    committed_fb_.reset();
    tx_fb_.reset();
    has_committed_fb_ = false;
    initialized_ = false;
    return Display::reset();
  }

  EspResult<> Jd79660::set_sleep(bool sleep) {
    if (sleep) {
      wait_for_commit();
      power_off_panel();
    }
    return ESP_OK;
  }

  void Jd79660::fill_framebuffer(EpdColor color) {
    if (!staging_fb_) return;
    const uint8_t c = static_cast<uint8_t>(color) & 0x03;
    const uint8_t packed = static_cast<uint8_t>((c << 6) | (c << 4) | (c << 2) | c);
    std::memset(staging_fb_.data(), packed, staging_fb_.size());
  }

  void Jd79660::set_pixel(int x, int y, EpdColor color) {
    if (!staging_fb_ || x < 0 || y < 0 || x >= config_.width || y >= config_.height) return;
    const size_t byte_idx = static_cast<size_t>(y) * stride_bytes_ + static_cast<size_t>(x / 4);
    const uint8_t shift = static_cast<uint8_t>((3 - (x & 3)) * 2);
    const uint8_t c = static_cast<uint8_t>(color) & 0x03;
    staging_fb_[byte_idx] =
        static_cast<uint8_t>((staging_fb_[byte_idx] & ~(0x03U << shift)) | (c << shift));
  }

  uint32_t Jd79660::framebuffer_hash() const {
    if (!staging_fb_) return 0;
    return hash_buffer(staging_fb_.span());
  }

  EspResult<> Jd79660::draw_bitmap(int x_start, int y_start, int width, int height,
                                   const void* color_data, uint32_t stride_bytes) {
    if (!initialized_ || !staging_fb_ || !color_data) {
      notify_flush_ready();
      return ESP_ERR_INVALID_STATE;
    }

    const uint8_t* src_bytes = static_cast<const uint8_t*>(color_data);
    const uint32_t row_stride =
        (stride_bytes != 0) ? stride_bytes : static_cast<uint32_t>(width * 2);

    if (dither_mode_ == EpdDitherMode::Nearest) {
      for (int row = 0; row < height; ++row) {
        const int dy = y_start + row;
        if (dy < 0 || dy >= config_.height) continue;
        const uint16_t* src_row = reinterpret_cast<const uint16_t*>(src_bytes + row * row_stride);
        for (int col = 0; col < width; ++col) {
          const int dx = x_start + col;
          if (dx < 0 || dx >= config_.width) continue;
          set_pixel(dx, dy, quantize_rgb565(src_row[col]));
        }
      }
    } else {
      // Floyd-Steinberg error diffusion using two rolling int16 RGB error rows.
      const size_t row_elems = static_cast<size_t>(width + 2) * 3U;
      HeapBuffer<int16_t> err_buf;
      if (!err_buf.allocate(row_elems * 2U, MALLOC_CAP_DEFAULT)) {
        for (int row = 0; row < height; ++row) {
          const int dy = y_start + row;
          if (dy < 0 || dy >= config_.height) continue;
          const uint16_t* src_row = reinterpret_cast<const uint16_t*>(src_bytes + row * row_stride);
          for (int col = 0; col < width; ++col) {
            const int dx = x_start + col;
            if (dx < 0 || dx >= config_.width) continue;
            set_pixel(dx, dy, quantize_rgb565(src_row[col]));
          }
        }
      } else {
        std::memset(err_buf.data(), 0, err_buf.size_bytes());
        int16_t* cur_err = err_buf.data();
        int16_t* nxt_err = err_buf.data() + row_elems;

        for (int row = 0; row < height; ++row) {
          std::memset(nxt_err, 0, row_elems * sizeof(int16_t));
          const int dy = y_start + row;
          const uint16_t* src_row = reinterpret_cast<const uint16_t*>(src_bytes + row * row_stride);
          for (int col = 0; col < width; ++col) {
            uint8_t r8 = 0, g8 = 0, b8 = 0;
            unpack_rgb565(src_row[col], r8, g8, b8);

            const size_t idx = static_cast<size_t>(col + 1) * 3U;
            const int r = std::clamp(static_cast<int>(r8) + (cur_err[idx + 0] / 16), 0, 255);
            const int g = std::clamp(static_cast<int>(g8) + (cur_err[idx + 1] / 16), 0, 255);
            const int b = std::clamp(static_cast<int>(b8) + (cur_err[idx + 2] / 16), 0, 255);

            const EpdColor q = quantize_rgb888(static_cast<uint8_t>(r), static_cast<uint8_t>(g),
                                               static_cast<uint8_t>(b));
            const int dx = x_start + col;
            if (dy >= 0 && dy < config_.height && dx >= 0 && dx < config_.width) {
              set_pixel(dx, dy, q);
            }

            const Rgb& pal = kPaletteRgb[static_cast<uint8_t>(q)];
            const int er = r - pal.r;
            const int eg = g - pal.g;
            const int eb = b - pal.b;

            auto add_err = [](int16_t* dst, size_t off, int dr, int dg, int db, int w) {
              dst[off + 0] = static_cast<int16_t>(dst[off + 0] + dr * w);
              dst[off + 1] = static_cast<int16_t>(dst[off + 1] + dg * w);
              dst[off + 2] = static_cast<int16_t>(dst[off + 2] + db * w);
            };
            add_err(cur_err, static_cast<size_t>(col + 2) * 3U, er, eg, eb, 7);
            add_err(nxt_err, static_cast<size_t>(col + 0) * 3U, er, eg, eb, 3);
            add_err(nxt_err, static_cast<size_t>(col + 1) * 3U, er, eg, eb, 5);
            add_err(nxt_err, static_cast<size_t>(col + 2) * 3U, er, eg, eb, 1);
          }
          std::swap(cur_err, nxt_err);
        }
      }
    }

    notify_flush_ready();
    return ESP_OK;
  }

  EspResult<> Jd79660::refresh_async(bool force) {
    return refresh_async(refresh_mode_, force);
  }

  EspResult<> Jd79660::refresh_async(EpdRefreshMode mode, bool force) {
    if (!initialized_) return ESP_ERR_INVALID_STATE;
    if (lv_display_) {
      Display::Guard lock;
      lv_refr_now(lv_display_);
    }
    return commit_async(mode, force);
  }

  void Jd79660::refresh_now() {
    if (!initialized_) return;
    if (EspError err = refresh_async(refresh_mode_, false)) {
      err.log(TAG, "refresh_async failed");
      return;
    }
    wait_for_commit();
  }

  EspResult<> Jd79660::mirror(bool mirror_x, bool mirror_y) {
    std::lock_guard lock(commit_mtx_);
    mirror_x_ = mirror_x;
    mirror_y_ = mirror_y;
    return ESP_OK;
  }

  void Jd79660::set_border(EpdBorder border) {
    std::lock_guard lock(commit_mtx_);
    border_ = border;
  }

  EpdBorder Jd79660::border() const {
    std::lock_guard lock(commit_mtx_);
    return border_;
  }

  void Jd79660::set_pll_rate(EpdPllRate rate) {
    std::lock_guard lock(commit_mtx_);
    pll_rate_ = rate;
  }

  EpdPllRate Jd79660::pll_rate() const {
    std::lock_guard lock(commit_mtx_);
    return pll_rate_;
  }

  void Jd79660::set_fast_temp_code(uint8_t code) {
    std::lock_guard lock(commit_mtx_);
    fast_temp_code_ = code;
  }

  uint8_t Jd79660::fast_temp_code() const {
    std::lock_guard lock(commit_mtx_);
    return fast_temp_code_;
  }

  void Jd79660::set_partial_mode(EpdPartialMode mode) {
    std::lock_guard lock(commit_mtx_);
    partial_mode_ = mode;
    if (mode != EpdPartialMode::Manual) {
      partial_window_ = {};
    }
  }

  EpdPartialMode Jd79660::partial_mode() const {
    std::lock_guard lock(commit_mtx_);
    return partial_mode_;
  }

  void Jd79660::set_partial_window(uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
    if (w == 0 || h == 0 || config_.width == 0 || config_.height == 0) {
      clear_partial_window();
      return;
    }
    const uint16_t x0 = static_cast<uint16_t>(std::min<uint16_t>(x, config_.width - 1) & ~3U);
    const uint16_t x1_raw = static_cast<uint16_t>(std::min<uint32_t>(
        static_cast<uint32_t>(x) + w - 1U, static_cast<uint32_t>(config_.width - 1U)));
    const uint16_t x1 = static_cast<uint16_t>(
        std::min<uint32_t>(x1_raw | 3U, static_cast<uint32_t>(config_.width - 1U)));
  uint16_t y0 = std::min<uint16_t>(y, config_.height - 1);
  uint16_t y1 = static_cast<uint16_t>(std::min<uint32_t>(
      static_cast<uint32_t>(y) + h - 1U, static_cast<uint32_t>(config_.height - 1U)));
  if (y1 == y0) {
      if (y1 + 1U < config_.height) {
        ++y1;
      } else if (y0 > 0U) {
        --y0;
      }
  }

  std::lock_guard lock(commit_mtx_);
  partial_window_ = {
      .x_start = x0,
      .x_end = x1,
      .y_start = y0,
      .y_end = y1,
      .enabled = (x1 > x0 && y1 > y0),
  };
  partial_mode_ = partial_window_.enabled ? EpdPartialMode::Manual : EpdPartialMode::Off;
  }

  void Jd79660::clear_partial_window() {
    std::lock_guard lock(commit_mtx_);
    partial_window_ = {};
    partial_mode_ = EpdPartialMode::Off;
  }

  EpdPartialWindow Jd79660::partial_window() const {
    std::lock_guard lock(commit_mtx_);
    return partial_window_;
  }

  uint32_t Jd79660::last_commit_duration_ms() const {
    std::lock_guard lock(commit_mtx_);
    return last_commit_ms_;
  }

  EspResult<> Jd79660::commit_async(bool force) {
    return commit_async(refresh_mode_, force);
  }

  EspResult<> Jd79660::commit_async(EpdRefreshMode mode, bool force) {
    if (!initialized_ || !staging_fb_ || !pending_fb_ || !inflight_fb_ || !committed_fb_ ||
        !tx_fb_) {
      return ESP_ERR_INVALID_STATE;
    }

    CommitOptions opts{};
    uint32_t hash = 0;
    {
      std::lock_guard lock(commit_mtx_);
      opts = {
          .mode = mode,
          .border = border_,
          .pll = pll_rate_,
          .partial_mode = partial_mode_,
          .partial = partial_window_,
          .fast_temp_code = fast_temp_code_,
          .mirror_x = mirror_x_,
          .mirror_y = mirror_y_,
      };
      hash = hash_buffer(staging_fb_.span(), pack_panel_cfg_tag(opts));
      if (!force && !committing_ && !has_pending_ && has_committed_ &&
          hash == last_committed_hash_) {
        ESP_LOGI(TAG, "Framebuffer unchanged (hash=0x%08lx); skipping e-Paper refresh",
                 static_cast<unsigned long>(hash));
        last_commit_result_ = ESP_OK;
        return ESP_OK;
      }
    }

    if (EspError err = ensure_worker_started()) return err;

    {
      std::lock_guard lock(commit_mtx_);
      std::memcpy(pending_fb_.data(), staging_fb_.data(), staging_fb_.size());
      pending_opts_ = opts;
      pending_hash_ = hash;
      pending_force_ = pending_force_ || force;
      has_pending_ = true;
      xEventGroupClearBits(state_events_, kIdleBit);
    }
    xSemaphoreGive(worker_sem_);
    return ESP_OK;
  }

  EspResult<> Jd79660::commit(bool force) {
    return commit(refresh_mode_, force);
  }

  EspResult<> Jd79660::commit(EpdRefreshMode mode, bool force) {
    if (EspError err = commit_async(mode, force)) return err;
    wait_for_commit();
    std::lock_guard lock(commit_mtx_);
    return last_commit_result_;
  }

  void Jd79660::wait_for_commit() {
    if (!state_events_) return;
    xEventGroupWaitBits(state_events_, kIdleBit, pdFALSE, pdTRUE, portMAX_DELAY);
  }

  bool Jd79660::is_committing() const {
    std::lock_guard lock(commit_mtx_);
    return committing_ || has_pending_;
  }

  void Jd79660::release_spi_handles() {
    if (config_.owns_io_handle && config_.io_handle) {
      esp_lcd_panel_io_del(config_.io_handle);
      config_.io_handle = nullptr;
      config_.owns_io_handle = false;
    }
    if (config_.owns_spi_bus) {
      spi_bus_free(config::SpiBus::SPI_HOST);
      config_.owns_spi_bus = false;
    }
  }

  void Jd79660::park_pins_low() {
    busy_irq_.reset();
    if constexpr (config::Display::PIN_RESET != GPIO_NUM_NC) {
      gpio_hold_dis(config::Display::PIN_RESET);
    }
    // Drive SPI and control lines LOW before cutting EPD3V3_EN so no pin back-powers the
    // JD79660AA through its ESD protection diodes.
    set_pin_output_level(config::SpiBus::PIN_SERIAL_CLOCK, 0);
    set_pin_output_level(config::SpiBus::PIN_MOSI, 0);
    set_pin_output_level(config::Display::PIN_CHIP_SELECT, 0);
    set_pin_output_level(config::Display::PIN_DATA_COMMAND, 0);
    set_pin_output_level(config::Display::PIN_RESET, 0);
    if constexpr (config::Display::PIN_BUSY != GPIO_NUM_NC) {
      gpio_reset_pin(config::Display::PIN_BUSY);
      gpio_set_direction(config::Display::PIN_BUSY, GPIO_MODE_INPUT);
      gpio_set_pull_mode(config::Display::PIN_BUSY, GPIO_FLOATING);
    }
  }

  EspResult<> Jd79660::power_on_panel() {
    if (panel_powered_) return ESP_OK;

    if constexpr (config::Display::PIN_POWER_ENABLE != GPIO_NUM_NC) {
      BoardPower::set_epd_power(true);
      vTaskDelay(pdMS_TO_TICKS(15) + 1);
    }

    if (!config_.io_handle) {
      auto spi_cfg = init_spi_display(this);
      if (!spi_cfg) {
        BoardPower::set_epd_power(false);
        return spi_cfg.strip().log_error(TAG, "Failed to re-init SPI for JD79660");
      }
      config_ = *spi_cfg;
    }

    if constexpr (config::Display::PIN_RESET != GPIO_NUM_NC) {
      set_pin_output_level(config::Display::PIN_RESET, 1);
    }

    if constexpr (config::Display::PIN_BUSY != GPIO_NUM_NC) {
      busy_irq_.emplace(config::Display::PIN_BUSY);
      const gpio_int_type_t edge =
          config::Display::BUSY_ACTIVE_LOW ? GPIO_INTR_POSEDGE : GPIO_INTR_NEGEDGE;
      if (EspError err = busy_irq_->attach({.intr = edge, .pull = GPIO_FLOATING},
                                           &Jd79660::on_busy_irq, this)) {
        busy_irq_.reset();
        err.log(TAG, "Failed to attach BUSY_N interrupt; falling back to polling");
      }
    }

    panel_powered_ = true;
    return ESP_OK;
  }

  void Jd79660::power_off_panel() {
    release_spi_handles();
    park_pins_low();
    if constexpr (config::Display::PIN_POWER_ENABLE != GPIO_NUM_NC) {
      BoardPower::set_epd_power(false);
    }
    panel_powered_ = false;
  }

  EspResult<> Jd79660::send_cmd(uint8_t cmd) {
    if (!config_.io_handle) return ESP_ERR_INVALID_STATE;
    return esp_lcd_panel_io_tx_param(config_.io_handle, cmd, nullptr, 0);
  }

  EspResult<> Jd79660::send_cmd_data(uint8_t cmd, const uint8_t* data, size_t len) {
    if (!config_.io_handle) return ESP_ERR_INVALID_STATE;
    return esp_lcd_panel_io_tx_param(config_.io_handle, cmd, data, len);
  }

  EspResult<> Jd79660::hw_reset() {
    if constexpr (config::Display::PIN_RESET != GPIO_NUM_NC) {
      gpio_hold_dis(config::Display::PIN_RESET);
      gpio_set_level(config::Display::PIN_RESET, 1);
      vTaskDelay(pdMS_TO_TICKS(50) + 1);
      gpio_set_level(config::Display::PIN_RESET, 0);
      vTaskDelay(pdMS_TO_TICKS(20) + 1);
      gpio_set_level(config::Display::PIN_RESET, 1);
      // Hold RST HIGH across automatic light sleep during the 12-20 s refresh.
      gpio_hold_en(config::Display::PIN_RESET);
      vTaskDelay(pdMS_TO_TICKS(50) + 1);
    }
    return ESP_OK;
  }

  EspResult<> Jd79660::wait_busy(uint32_t timeout_ms) {
    if constexpr (config::Display::PIN_BUSY == GPIO_NUM_NC) {
      vTaskDelay(pdMS_TO_TICKS(100) + 1);
      return ESP_OK;
    }

    // Give the controller a brief moment to assert BUSY_N after a command.
    vTaskDelay(pdMS_TO_TICKS(20) + 1);
    if (busy_sem_) xSemaphoreTake(busy_sem_, 0);

    const int64_t deadline_us = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000LL;
    while (!is_panel_idle()) {
      const int64_t remaining_us = deadline_us - esp_timer_get_time();
      if (remaining_us <= 0) {
        ESP_LOGE(TAG, "Timed out waiting for BUSY_N after %lu ms",
                 static_cast<unsigned long>(timeout_ms));
        return ESP_ERR_TIMEOUT;
      }
      const uint32_t slice_ms =
          static_cast<uint32_t>(std::min<int64_t>(remaining_us / 1000LL, 500LL));
      const TickType_t wait_ticks = std::max<TickType_t>(1, pdMS_TO_TICKS(slice_ms));
      if (busy_sem_ && busy_irq_) {
        xSemaphoreTake(busy_sem_, wait_ticks);
      } else {
        vTaskDelay(wait_ticks);
      }
    }
    return ESP_OK;
  }

  EspResult<> Jd79660::init_controller(const CommitOptions& opts) {
    if (EspError err = hw_reset()) return err;

    // R00H (PSR) param 0: bit 0 RST_N=1, bit 1 SHD_N=1, bit 2 SHL (1=shift right, 0=mirror X),
    // bit 3 UD (1=scan up, 0=mirror Y).
    // Param 1 = 0x29: TS_AUTO=1 (auto internal temperature read on RST_N), FOPT=1, VC_LUTZ=1.
    uint8_t psr0 = 0x0F;
    if (opts.mirror_x) psr0 &= static_cast<uint8_t>(~(1U << 2));
    if (opts.mirror_y) psr0 &= static_cast<uint8_t>(~(1U << 3));

    // R50H (CDI): VBD[2:0] in bits [7:5], DDX=1 (bit 4), CDI[3:0]=0111 (10 hsync).
    const uint8_t cdi = static_cast<uint8_t>((static_cast<uint8_t>(opts.border) << 5) | 0x17U);

    const uint8_t reg_4d[] = {0x78};
    const uint8_t reg_psr[] = {psr0, 0x29};
    const uint8_t reg_btst[] = {0x0D, 0x12, 0x30, 0x20, 0x19, 0x2A, 0x22};
    const uint8_t reg_cdi[] = {cdi};
    const uint8_t reg_tres[] = {
        static_cast<uint8_t>(config_.width >> 8),
        static_cast<uint8_t>(config_.width & 0xFF),
        static_cast<uint8_t>(config_.height >> 8),
        static_cast<uint8_t>(config_.height & 0xFF),
    };
    const uint8_t reg_e9[] = {0x01};
    const uint8_t reg_pll[] = {static_cast<uint8_t>(opts.pll)};

    if (EspError err = send_cmd_data(0x4D, reg_4d, sizeof(reg_4d))) return err;
    if (EspError err = send_cmd_data(0x00, reg_psr, sizeof(reg_psr))) return err;
    if (EspError err = send_cmd_data(0x06, reg_btst, sizeof(reg_btst))) return err;
    if (EspError err = send_cmd_data(0x50, reg_cdi, sizeof(reg_cdi))) return err;
    if (EspError err = send_cmd_data(0x61, reg_tres, sizeof(reg_tres))) return err;
    if (EspError err = send_cmd_data(0xE9, reg_e9, sizeof(reg_e9))) return err;
    if (EspError err = send_cmd_data(0x30, reg_pll, sizeof(reg_pll))) return err;

    // Experimental partial window (R83H PTL) if enabled.
    if (opts.partial.enabled) {
      const uint8_t reg_ptl[9] = {
          static_cast<uint8_t>((opts.partial.x_start >> 8) & 0x03U),
          static_cast<uint8_t>(opts.partial.x_start & 0xFCU),
          static_cast<uint8_t>((opts.partial.x_end >> 8) & 0x03U),
          static_cast<uint8_t>((opts.partial.x_end & 0xFCU) | 0x03U),
          static_cast<uint8_t>((opts.partial.y_start >> 8) & 0x03U),
          static_cast<uint8_t>(opts.partial.y_start & 0xFFU),
          static_cast<uint8_t>((opts.partial.y_end >> 8) & 0x03U),
          static_cast<uint8_t>(opts.partial.y_end & 0xFFU),
          0x01U,  // PMODE = 1 (enable partial mode)
      };
      if (EspError err = send_cmd_data(0x83, reg_ptl, sizeof(reg_ptl))) return err;
    }

    // Power ON (PON) and wait for booster ready.
    if (EspError err = send_cmd(0x04)) return err;
    if (EspError err = wait_busy(5000)) return err;

    if (opts.mode == EpdRefreshMode::Fast) {
      const uint8_t reg_e0[] = {0x02};
      const uint8_t reg_e6[] = {opts.fast_temp_code};
      const uint8_t reg_a5[] = {0x00};
      if (EspError err = send_cmd_data(0xE0, reg_e0, sizeof(reg_e0))) return err;
      if (EspError err = send_cmd_data(0xE6, reg_e6, sizeof(reg_e6))) return err;
      if (EspError err = send_cmd_data(0xA5, reg_a5, sizeof(reg_a5))) return err;
      if (EspError err = wait_busy(5000)) return err;
    }

    return ESP_OK;
  }

    EspResult<> Jd79660::commit_buffer_blocking(std::span<const uint8_t> tx_data,
                                                const CommitOptions& opts) {
      const int64_t t_start = esp_timer_get_time();
      if (opts.partial.enabled) {
        const uint16_t pw = static_cast<uint16_t>(opts.partial.x_end - opts.partial.x_start + 1U);
        const uint16_t ph = static_cast<uint16_t>(opts.partial.y_end - opts.partial.y_start + 1U);
        ESP_LOGI(
            TAG,
            "Starting e-Paper commit (mode=%s, pll=0x%02x, e6=0x%02x, ptl=1 [%u..%u,%u..%u] "
            "%ux%u %u B, border=%u)...",
            opts.mode == EpdRefreshMode::Fast ? "Fast" : "Standard",
            static_cast<unsigned>(opts.pll), static_cast<unsigned>(opts.fast_temp_code),
            static_cast<unsigned>(opts.partial.x_start), static_cast<unsigned>(opts.partial.x_end),
            static_cast<unsigned>(opts.partial.y_start), static_cast<unsigned>(opts.partial.y_end),
            static_cast<unsigned>(pw), static_cast<unsigned>(ph),
            static_cast<unsigned>(tx_data.size()), static_cast<unsigned>(opts.border));
      } else {
        ESP_LOGI(TAG,
                 "Starting e-Paper commit (mode=%s, pll=0x%02x, e6=0x%02x, ptl=0, mirror=%d/%d, "
                 "border=%u, %u B)...",
                 opts.mode == EpdRefreshMode::Fast ? "Fast" : "Standard",
                 static_cast<unsigned>(opts.pll), static_cast<unsigned>(opts.fast_temp_code),
                 opts.mirror_x ? 1 : 0, opts.mirror_y ? 1 : 0, static_cast<unsigned>(opts.border),
                 static_cast<unsigned>(tx_data.size()));
      }

      struct RailGuard {
        Jd79660* self;
        ~RailGuard() { self->power_off_panel(); }
      } rail_guard{this};

      if (EspError err = power_on_panel()) return err;
      if (EspError err = init_controller(opts)) return err;

      // Stream the 2-bpp framebuffer (or compacted PTL sub-rectangle) via SPI DMA (0x10).
      if (SemaphoreHandle_t sem = flush_sem()) {
        xSemaphoreTake(sem, 0);
      }
        if (EspError err = esp_lcd_panel_io_tx_color(config_.io_handle, 0x10, tx_data.data(),
                                                     tx_data.size())) {
          return err.log(TAG, "SPI framebuffer DMA transfer failed");
        }
        if (SemaphoreHandle_t sem = flush_sem()) {
          if (xSemaphoreTake(sem, pdMS_TO_TICKS(1000)) != pdTRUE) {
            ESP_LOGE(TAG, "Timed out waiting for SPI DMA completion");
            return ESP_ERR_TIMEOUT;
          }
        }

        // Display Refresh (DRF) — takes ~11.1 s (Fast 120 Hz), ~17.6 s (Fast Dynamic), or ~20.6 s
        // (Standard); waits ticklessly on BUSY_N.
        const uint8_t zero = 0x00;
        if (EspError err = send_cmd_data(0x12, &zero, 1)) return err;
        if (EspError err = wait_busy(35000)) return err;

        // Power OFF (POF) + Deep Sleep (DSLP) before rail_guard isolates pins and cuts EPD3V3_EN.
        if (EspError err = send_cmd_data(0x02, &zero, 1)) return err;
        wait_busy(5000).log_error(TAG, "POF busy wait timed out");

        const uint8_t dslp_check = 0xA5;
        send_cmd_data(0x07, &dslp_check, 1).log_error(TAG, "DSLP command failed");

        const int64_t elapsed_ms = (esp_timer_get_time() - t_start) / 1000LL;
        {
          std::lock_guard lock(commit_mtx_);
          last_commit_ms_ = static_cast<uint32_t>(elapsed_ms);
        }
        ESP_LOGI(TAG, "e-Paper commit complete in %lld ms", elapsed_ms);
        return ESP_OK;
      }

    }  // namespace halpp
