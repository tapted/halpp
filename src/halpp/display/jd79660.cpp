#include "halpp/display/jd79660.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <driver/gpio.h>
#include <driver/spi_master.h>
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

  if (!framebuffer_.allocate(fb_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL)) {
    ESP_LOGE(TAG, "Failed to allocate %u-byte 2-bpp DMA framebuffer",
             static_cast<unsigned>(fb_bytes));
    return ESP_ERR_NO_MEM;
  }
  fill_framebuffer(EpdColor::White);

  if (!busy_sem_) {
    busy_sem_ = xSemaphoreCreateBinary();
    if (!busy_sem_) return ESP_ERR_NO_MEM;
  }

  // Ensure direct-transfer semaphore exists for commit() DMA waits.
  begin_direct();

  // Park the panel unpowered with isolated pins until the first commit() so waking from deep
  // sleep without needing a display update spends zero power on the e-Paper rail.
  power_off_panel();

  initialized_ = true;
  ESP_LOGI(TAG, "JD79660 initialized (%ux%u, %u B 2-bpp buffer, rail parked OFF)", config_.width,
           config_.height, static_cast<unsigned>(fb_bytes));
  return ESP_OK;
}

EspResult<> Jd79660::reset() {
  power_off_panel();
  busy_irq_.reset();
  if (busy_sem_) {
    vSemaphoreDelete(busy_sem_);
    busy_sem_ = nullptr;
  }
  framebuffer_.reset();
  initialized_ = false;
  dirty_ = false;
  has_committed_ = false;
  return Display::reset();
}

EspResult<> Jd79660::set_sleep(bool sleep) {
  if (sleep) {
    power_off_panel();
  }
  return ESP_OK;
}

void Jd79660::fill_framebuffer(EpdColor color) {
  if (!framebuffer_) return;
  const uint8_t c = static_cast<uint8_t>(color) & 0x03;
  const uint8_t packed = static_cast<uint8_t>((c << 6) | (c << 4) | (c << 2) | c);
  std::memset(framebuffer_.data(), packed, framebuffer_.size());
  dirty_ = true;
}

void Jd79660::set_pixel(int x, int y, EpdColor color) {
  if (!framebuffer_ || x < 0 || y < 0 || x >= config_.width || y >= config_.height) return;
  const size_t byte_idx = static_cast<size_t>(y) * stride_bytes_ + static_cast<size_t>(x / 4);
  const uint8_t shift = static_cast<uint8_t>((3 - (x & 3)) * 2);
  const uint8_t c = static_cast<uint8_t>(color) & 0x03;
  framebuffer_[byte_idx] =
      static_cast<uint8_t>((framebuffer_[byte_idx] & ~(0x03U << shift)) | (c << shift));
  dirty_ = true;
}

uint32_t Jd79660::framebuffer_hash() const {
  if (!framebuffer_) return 0;
  uint32_t hash = 2166136261U;
  for (uint8_t b : framebuffer_.span()) {
    hash ^= b;
    hash *= 16777619U;
  }
  return hash;
}

EspResult<> Jd79660::draw_bitmap(int x_start, int y_start, int width, int height,
                                 const void* color_data, uint32_t stride_bytes) {
  if (!initialized_ || !framebuffer_ || !color_data) {
    notify_flush_ready();
    return ESP_ERR_INVALID_STATE;
  }

  const uint8_t* src_bytes = static_cast<const uint8_t*>(color_data);
  const uint32_t row_stride = (stride_bytes != 0) ? stride_bytes : static_cast<uint32_t>(width * 2);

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
    // Floyd-Steinberg error diffusion using two rolling int16 RGB error rows (no PSRAM bounce).
    const size_t row_elems = static_cast<size_t>(width + 2) * 3U;
    HeapBuffer<int16_t> err_buf;
    if (!err_buf.allocate(row_elems * 2U, MALLOC_CAP_DEFAULT)) {
      // Graceful fallback to nearest color if transient allocation fails.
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

  dirty_ = true;
  notify_flush_ready();
  return ESP_OK;
}

void Jd79660::refresh_now() {
  if (lv_display_) {
    Display::Guard lock;
    lv_refr_now(lv_display_);
  }
  const uint32_t hash = framebuffer_hash();
  if (!dirty_ && has_committed_ && hash == last_committed_hash_) {
    ESP_LOGI(TAG, "Framebuffer unchanged (hash=0x%08lx); skipping e-Paper refresh",
             static_cast<unsigned long>(hash));
    return;
  }
  commit(refresh_mode_).log_error(TAG, "e-Paper commit failed");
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
    vTaskDelay(pdMS_TO_TICKS(15));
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
    gpio_set_level(config::Display::PIN_RESET, 1);
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(config::Display::PIN_RESET, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(config::Display::PIN_RESET, 1);
    vTaskDelay(pdMS_TO_TICKS(50));
  }
  return ESP_OK;
}

EspResult<> Jd79660::wait_busy(uint32_t timeout_ms) {
  if constexpr (config::Display::PIN_BUSY == GPIO_NUM_NC) {
    vTaskDelay(pdMS_TO_TICKS(100));
    return ESP_OK;
  }

  // Give the controller a brief moment to assert BUSY_N after a command.
  vTaskDelay(pdMS_TO_TICKS(20));
  if (busy_sem_) xSemaphoreTake(busy_sem_, 0);

  const int64_t deadline_us = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000LL;
  while (!is_panel_idle()) {
    if (esp_timer_get_time() >= deadline_us) {
      ESP_LOGE(TAG, "Timed out waiting for BUSY_N after %lu ms",
               static_cast<unsigned long>(timeout_ms));
      return ESP_ERR_TIMEOUT;
    }
    if (busy_sem_ && busy_irq_) {
      xSemaphoreTake(busy_sem_, pdMS_TO_TICKS(200));
    } else {
      vTaskDelay(pdMS_TO_TICKS(20));
    }
  }
  return ESP_OK;
}

EspResult<> Jd79660::init_controller(EpdRefreshMode mode) {
  if (EspError err = hw_reset()) return err;

  const uint8_t reg_4d[] = {0x78};
  const uint8_t reg_psr[] = {0x0F, 0x29};
  const uint8_t reg_btst[] = {0x0D, 0x12, 0x30, 0x20, 0x19, 0x2A, 0x22};
  const uint8_t reg_cdi[] = {0x37};
  const uint8_t reg_tres[] = {
      static_cast<uint8_t>(config_.width >> 8),
      static_cast<uint8_t>(config_.width & 0xFF),
      static_cast<uint8_t>(config_.height >> 8),
      static_cast<uint8_t>(config_.height & 0xFF),
  };
  const uint8_t reg_e9[] = {0x01};
  const uint8_t reg_pll[] = {0x08};

  if (EspError err = send_cmd_data(0x4D, reg_4d, sizeof(reg_4d))) return err;
  if (EspError err = send_cmd_data(0x00, reg_psr, sizeof(reg_psr))) return err;
  if (EspError err = send_cmd_data(0x06, reg_btst, sizeof(reg_btst))) return err;
  if (EspError err = send_cmd_data(0x50, reg_cdi, sizeof(reg_cdi))) return err;
  if (EspError err = send_cmd_data(0x61, reg_tres, sizeof(reg_tres))) return err;
  if (EspError err = send_cmd_data(0xE9, reg_e9, sizeof(reg_e9))) return err;
  if (EspError err = send_cmd_data(0x30, reg_pll, sizeof(reg_pll))) return err;

  // Power ON (PON) and wait for booster ready.
  if (EspError err = send_cmd(0x04)) return err;
  if (EspError err = wait_busy(5000)) return err;

  if (mode == EpdRefreshMode::Fast) {
    const uint8_t reg_e0[] = {0x02};
    const uint8_t reg_e6[] = {0x5D};
    const uint8_t reg_a5[] = {0x00};
    if (EspError err = send_cmd_data(0xE0, reg_e0, sizeof(reg_e0))) return err;
    if (EspError err = send_cmd_data(0xE6, reg_e6, sizeof(reg_e6))) return err;
    if (EspError err = send_cmd_data(0xA5, reg_a5, sizeof(reg_a5))) return err;
    if (EspError err = wait_busy(5000)) return err;
  }

  return ESP_OK;
}

EspResult<> Jd79660::commit() {
  return commit(refresh_mode_);
}

EspResult<> Jd79660::commit(EpdRefreshMode mode) {
  if (!initialized_ || !framebuffer_) return ESP_ERR_INVALID_STATE;

  const int64_t t_start = esp_timer_get_time();
  ESP_LOGI(TAG, "Starting e-Paper commit (mode=%s, %u bytes)...",
           mode == EpdRefreshMode::Fast ? "Fast" : "Standard",
           static_cast<unsigned>(framebuffer_.size()));

  struct RailGuard {
    Jd79660* self;
    ~RailGuard() { self->power_off_panel(); }
  } rail_guard{this};

  if (EspError err = power_on_panel()) return err;
  if (EspError err = init_controller(mode)) return err;

  // Stream the full 2-bpp framebuffer via SPI DMA (0x10 = Data Start Transmission).
  if (SemaphoreHandle_t sem = flush_sem()) {
    xSemaphoreTake(sem, 0);
  }
  if (EspError err = esp_lcd_panel_io_tx_color(config_.io_handle, 0x10, framebuffer_.data(),
                                               framebuffer_.size())) {
    return err.log(TAG, "SPI framebuffer DMA transfer failed");
  }
  if (SemaphoreHandle_t sem = flush_sem()) {
    if (xSemaphoreTake(sem, pdMS_TO_TICKS(1000)) != pdTRUE) {
      ESP_LOGE(TAG, "Timed out waiting for SPI DMA completion");
      return ESP_ERR_TIMEOUT;
    }
  }

  // Display Refresh (DRF) — takes ~12 s (Fast) or ~20 s (Standard); waits ticklessly on BUSY_N.
  const uint8_t zero = 0x00;
  if (EspError err = send_cmd_data(0x12, &zero, 1)) return err;
  if (EspError err = wait_busy(35000)) return err;

  // Power OFF (POF) + Deep Sleep (DSLP) before rail_guard isolates pins and cuts EPD3V3_EN.
  if (EspError err = send_cmd_data(0x02, &zero, 1)) return err;
  wait_busy(5000).log_error(TAG, "POF busy wait timed out");

  const uint8_t dslp_check = 0xA5;
  send_cmd_data(0x07, &dslp_check, 1).log_error(TAG, "DSLP command failed");

  last_committed_hash_ = framebuffer_hash();
  has_committed_ = true;
  dirty_ = false;

  const int64_t elapsed_ms = (esp_timer_get_time() - t_start) / 1000LL;
  ESP_LOGI(TAG, "e-Paper commit complete in %lld ms (hash=0x%08lx)", elapsed_ms,
           static_cast<unsigned long>(last_committed_hash_));
  return ESP_OK;
}

}  // namespace halpp
