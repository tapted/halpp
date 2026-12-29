#if __has_include(<led_strip_types.h>)
#include "halpp/led_strip/led_effects.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <esp_timer.h>
#include <variant>

#include "espbase/main_loop_task.hpp"
#include "halpp/led_strip/led_strip.hpp"

namespace halpp {
namespace {

struct RainbowData {
  uint32_t cycle_ms = 18000;  // 18 seconds for a full 360-degree sweep
};

struct FlashData {
  int toggles_left;
  bool state;
  uint8_t r, g, b;
};

struct BreatheData {
  uint32_t tick = 0;
  uint16_t hue = 0;
};

struct LightAnimData {
  LedStrip* strip;
  // std::monostate represents "no animation active"
  std::variant<std::monostate, RainbowData, FlashData, BreatheData> current_effect;
};

static constexpr auto gamma8 = []() {
  std::array<uint8_t, 256> table{};
  for (int i = 0; i < 256; ++i) {
    float normalized = i / 255.0f;
    // Gamma correction with gamma=3.0 (2.8 is standard, but needs std::pow).
    float gamma_corrected = normalized * normalized * normalized;
    table[i] = static_cast<uint8_t>((gamma_corrected * 255.0f) + 0.5f);
  }
  return table;
}();

static std::optional<MainLoopTask<LightAnimData>> anim_task;
static LightAnimData anim_data;

static std::optional<uint32_t> rainbow_step(MainLoopTask<LightAnimData>& task) {
  auto& rb = std::get<RainbowData>(task.data()->current_effect);
  int64_t now_ms = esp_timer_get_time() / 1000;
  uint16_t hue = (now_ms % rb.cycle_ms) * 360 / rb.cycle_ms;  // Interpolate.
  task.data()->strip->set_pixel_hsv(0, hue, 200, 200);
  return 50;
}

static std::optional<uint32_t> flash_step(MainLoopTask<LightAnimData>& task) {
  auto& fd = std::get<FlashData>(task.data()->current_effect);

  if (fd.toggles_left <= 0) {
    // Restore the final ON state before terminating
    task.data()->strip->set_pixel(0, fd.r, fd.g, fd.b);
    task.data()->strip->refresh();
    return std::nullopt;  // End the task
  }

  fd.state = !fd.state;
  if (fd.state) {
    task.data()->strip->set_pixel(0, fd.r, fd.g, fd.b);
  } else {
    task.data()->strip->set_pixel(0, 0, 0, 0);
  }

  task.data()->strip->refresh();
  fd.toggles_left--;

  return 250;  // Toggle every 250ms
}

static std::optional<uint32_t> breathe_step(MainLoopTask<LightAnimData>& task) {
  auto& bd = std::get<BreatheData>(task.data()->current_effect);

  // Create a 512-step cycle: 0 -> 255 -> 0
  uint16_t phase = bd.tick % 512;
  uint8_t linear_brightness = (phase < 256) ? phase : 511 - phase;

  // Map the linear 0-255 wave through the logarithmic curve
  uint8_t corrected_brightness = gamma8[linear_brightness];

  // Assumes a single LED at index 0
  task.data()->strip->set_pixel_hsv(0, bd.hue, 255, corrected_brightness);
  task.data()->strip->refresh();

  // Incrementing by larger numbers speeds up the breathing cycle
  bd.tick += 1;

  return 25;
}

// --- Math helpers for stateless multi-LED effects ---

constexpr uint8_t scale8(uint8_t value, uint8_t scale) {
  return static_cast<uint8_t>((static_cast<uint16_t>(value) * scale) / 255);
}

// Fast triangle wave: maps 0..255 phase -> 0..255..0
constexpr uint8_t triwave8(uint8_t x) {
  return (x < 128) ? static_cast<uint8_t>(x * 2) : static_cast<uint8_t>((255 - x) * 2);
}

// Smooth cubic ease-in-out approximation of a sine wave: maps 0..255 -> 0..255
constexpr uint8_t sinwave8(uint8_t x) {
  uint16_t t = triwave8(x);
  // Smoothstep: 3t^2 - 2t^3 in fixed point
  uint32_t t2 = (t * t) / 255;
  uint32_t result = (t2 * (765 - 2 * t)) / 255;
  return static_cast<uint8_t>(result > 255 ? 255 : result);
}

// Fast deterministic integer hash (splitmix32) for zero-RAM twinkle/fire effects
constexpr uint32_t hash32(uint32_t x) {
  x += 0x9e3779b9u;
  x = (x ^ (x >> 16)) * 0x85ebca6bu;
  x = (x ^ (x >> 13)) * 0xc2b2ae35u;
  return x ^ (x >> 16);
}

// Ping-pong index in [0, count - 1]
constexpr int32_t ping_pong(uint32_t step, uint32_t count) {
  if (count <= 1) return 0;
  uint32_t span = count - 1;
  uint32_t cycle = span * 2;
  uint32_t pos = step % cycle;
  return static_cast<int32_t>(pos <= span ? pos : cycle - pos);
}

// Writes warm white using the dedicated W channel on RGBW strips, or warm RGB fallback on RGB strips
void set_warm_white(LedStrip& strip, uint32_t index, uint8_t level) {
  if (strip.has_white()) {
    strip.set_pixel_rgbw(index, 0, 0, 0, level);
  } else {
    strip.set_pixel(index, level, scale8(level, 180), scale8(level, 80));
  }
}

// --- Built-in Multi-LED Effect Renderers ---

void render_rainbow_comet(const LedEffectContext& ctx) {
  const uint32_t n = ctx.strip.max_leds();
  const uint16_t base_hue = static_cast<uint16_t>((ctx.frame * 4) % 360);
  const int32_t comet_pos = ping_pong(ctx.frame, n);
  const uint8_t bg_val = std::max<uint8_t>(1, scale8(ctx.brightness, 220));
  const uint8_t comet_peak = std::min<uint8_t>(255, static_cast<uint16_t>(ctx.brightness) * 3);

  for (uint32_t i = 0; i < n; ++i) {
    int32_t dist = std::abs(static_cast<int32_t>(i) - comet_pos);
    if (dist < 6) {
      uint8_t w = static_cast<uint8_t>((static_cast<uint32_t>(6 - dist) * comet_peak) / 6);
      set_warm_white(ctx.strip, i, w);
    } else {
      uint16_t hue = static_cast<uint16_t>((base_hue + i * 3) % 360);
      ctx.strip.set_pixel_hsv(i, hue, 255, bg_val);
    }
  }
}

void render_rainbow_wave(const LedEffectContext& ctx) {
  const uint32_t n = ctx.strip.max_leds();
  const uint16_t base_hue = static_cast<uint16_t>((ctx.frame * 3) % 360);
  for (uint32_t i = 0; i < n; ++i) {
    uint16_t hue = static_cast<uint16_t>((base_hue + (i * 360) / std::max<uint32_t>(n, 1)) % 360);
    ctx.strip.set_pixel_hsv(i, hue, 255, ctx.brightness);
  }
}

void render_scanner(const LedEffectContext& ctx) {
  const uint32_t n = ctx.strip.max_leds();
  const int32_t head = ping_pong(ctx.frame, n);
  const int32_t tail_len = std::max<int32_t>(4, static_cast<int32_t>(n / 10));

  for (uint32_t i = 0; i < n; ++i) {
    int32_t dist = std::abs(static_cast<int32_t>(i) - head);
    if (dist < tail_len) {
      uint8_t linear = static_cast<uint8_t>(((tail_len - dist) * 255) / tail_len);
      uint8_t val = scale8(gamma8[linear], ctx.brightness);
      ctx.strip.set_pixel_hsv(i, ctx.hue, 255, val);
    } else {
      ctx.strip.set_pixel(i, 0, 0, 0);
    }
  }
}

void render_warm_twinkle(const LedEffectContext& ctx) {
  const uint32_t n = ctx.strip.max_leds();
  const uint8_t peak = std::min<uint8_t>(255, static_cast<uint16_t>(ctx.brightness) * 2);

  for (uint32_t i = 0; i < n; ++i) {
    uint32_t h = hash32(i * 2654435761u);
    uint8_t speed = static_cast<uint8_t>(1 + (h & 0x03));
    uint8_t offset = static_cast<uint8_t>((h >> 8) & 0xFF);
    uint8_t phase = static_cast<uint8_t>(ctx.frame * speed + offset);
    uint8_t wave = sinwave8(phase);
    // Keep most LEDs dim/off so individual stars pop
    uint8_t level = (wave > 120) ? scale8(gamma8[static_cast<uint8_t>((wave - 120) * 255 / 135)], peak)
                                 : scale8(ctx.brightness, 24);
    set_warm_white(ctx.strip, i, level);
  }
}

void render_ocean_breeze(const LedEffectContext& ctx) {
  const uint32_t n = ctx.strip.max_leds();
  for (uint32_t i = 0; i < n; ++i) {
    uint8_t w1 = sinwave8(static_cast<uint8_t>(i * 5 + ctx.frame * 2));
    uint8_t w2 = sinwave8(static_cast<uint8_t>(i * 9 - ctx.frame * 3));
    uint8_t blend = static_cast<uint8_t>((static_cast<uint16_t>(w1) + w2) / 2);
    // Hue sweeps between deep blue (220) and seafoam cyan (160)
    uint16_t hue = static_cast<uint16_t>(160 + (static_cast<uint32_t>(blend) * 60) / 255);
    uint8_t val = scale8(static_cast<uint8_t>(64 + (blend * 191) / 255), ctx.brightness);
    ctx.strip.set_pixel_hsv(i, hue, 240, val);
  }
}

void render_campfire(const LedEffectContext& ctx) {
  const uint32_t n = ctx.strip.max_leds();
  // Change flicker seed every 2 frames for natural organic ember motion
  const uint32_t tick = ctx.frame / 2;

  for (uint32_t i = 0; i < n; ++i) {
    uint32_t h1 = hash32(i * 73856093u ^ (tick * 19349663u));
    uint32_t h2 = hash32(i * 73856093u ^ ((tick + 1) * 19349663u));
    uint8_t raw1 = static_cast<uint8_t>(h1 & 0xFF);
    uint8_t raw2 = static_cast<uint8_t>(h2 & 0xFF);
    uint8_t flicker = (ctx.frame & 1) ? static_cast<uint8_t>((raw1 + raw2) / 2) : raw1;

    uint8_t r = scale8(static_cast<uint8_t>(120 + (flicker * 135) / 255), ctx.brightness);
    uint8_t g = scale8(gamma8[flicker] / 2, ctx.brightness);
    uint8_t w = (flicker > 225) ? scale8(static_cast<uint8_t>((flicker - 225) * 6), ctx.brightness)
                                : 0;

    if (ctx.strip.has_white()) {
      ctx.strip.set_pixel_rgbw(i, r, g, 0, w);
    } else {
      ctx.strip.set_pixel(i, r, static_cast<uint8_t>(std::min<uint16_t>(255, g + w)), 0);
    }
  }
}

void render_theater_chase(const LedEffectContext& ctx) {
  const uint32_t n = ctx.strip.max_leds();
  const uint32_t phase = ctx.frame % 3;
  const uint16_t base_hue = static_cast<uint16_t>((ctx.frame * 6) % 360);

  for (uint32_t i = 0; i < n; ++i) {
    if ((i % 3) == phase) {
      uint16_t hue = static_cast<uint16_t>((base_hue + i * 3) % 360);
      ctx.strip.set_pixel_hsv(i, hue, 255, ctx.brightness);
    } else {
      ctx.strip.set_pixel(i, 0, 0, 0);
    }
  }
}

void render_aurora(const LedEffectContext& ctx) {
  const uint32_t n = ctx.strip.max_leds();
  for (uint32_t i = 0; i < n; ++i) {
    uint8_t wave_a = sinwave8(static_cast<uint8_t>(i * 3 + ctx.frame));
    uint8_t wave_b = sinwave8(static_cast<uint8_t>(i * 7 - ctx.frame * 2));
    // Sweep between emerald green (130), teal (180), and violet (280)
    uint16_t hue = static_cast<uint16_t>(130 + (static_cast<uint32_t>(wave_a) * 150) / 255);
    uint8_t val = scale8(static_cast<uint8_t>(40 + (wave_b * 215) / 255), ctx.brightness);
    ctx.strip.set_pixel_hsv(i, hue, 235, val);
  }
}

// ### Single-Pixel LED Effects
//
// | **Candle** | Fix the `hue` to a yellow/orange value, and assign random values to `val` between
// a defined minimum and maximum using `esp_random()`. | 40 - 60 |
// | **Siren** | Toggle between two static `hue` values (like Red and Blue) every N frames using a simple modulus operator on a
// counter. | 150 - 200 |
// | **Strobe** | Rapidly toggle the `val` parameter between 0 and 255 every single frame. | 40 - 50 |

}  // namespace

// --- Legacy Single-LED Free Functions ---

void start_led_rainbow(LedStrip& strip) {
  // Resets (and joins) any previous task if it was running. There can be a delay here, but it
  // ensures that we don't modify anim_data while the previous task is still running.
  anim_task.emplace();
  anim_data.strip = &strip;
  anim_data.current_effect = RainbowData{};
  anim_task->start(&anim_data, rainbow_step);
}
void start_led_breathe(uint16_t hue, LedStrip& strip) {
  anim_task.emplace();
  anim_data.strip = &strip;
  anim_data.current_effect = BreatheData{0, hue};
  anim_task->start(&anim_data, breathe_step);
}
void start_led_flash(uint8_t r, uint8_t g, uint8_t b, bool end_in_on_state, int count,
                     LedStrip& strip) {
  anim_task.emplace();
  anim_data.strip = &strip;
  anim_data.current_effect = FlashData{count * 2, !end_in_on_state, r, g, b};
  anim_task->start(&anim_data, flash_step);
}
void stop_led_effects() {
  anim_task.reset();
}

uint16_t rgb_to_hue(uint8_t r, uint8_t g, uint8_t b) {
  uint8_t max_val = std::max({r, g, b});
  uint8_t min_val = std::min({r, g, b});
  uint8_t delta = max_val - min_val;

  // Grayscale colors (white, black, gray) have no hue
  if (delta == 0) return 0;

  int16_t hue = 0;
  if (max_val == r) {
    hue = 60 * (int16_t(g) - int16_t(b)) / delta;
  } else if (max_val == g) {
    hue = 60 * (int16_t(b) - int16_t(r)) / delta + 120;
  } else {
    hue = 60 * (int16_t(r) - int16_t(g)) / delta + 240;
  }

  // Wrap negative angles back around the 360-degree wheel
  if (hue < 0) hue += 360;

  return static_cast<uint16_t>(hue);
}

// --- LedAnimator Implementation ---

void LedAnimator::play(const LedEffect& effect) {
  if (!strip_ || !(*strip_) || !effect.render) return;

  effect_ = &effect;
  frame_ = 0;
  start_ms_ = esp_timer_get_time() / 1000;

  if (task_.running()) {
    task_.notify(true);
  } else {
    task_.start({.name = "led_animator", .prevent_light_sleep = true}, this, step, on_stop);
  }
}

void LedAnimator::stop(bool clear_strip) {
  clear_on_stop_ = clear_strip;
  effect_ = nullptr;
  if (task_.running()) {
    task_.politely_request_stop();
    task_.notify(false);
  } else if (clear_strip && strip_ && *strip_) {
    strip_->clear();
  }
}

std::optional<uint32_t> LedAnimator::step(MainLoopTask<LedAnimator>& task) {
  LedAnimator* self = task.data();
  if (!self || !self->effect_ || !self->strip_ || !(*self->strip_)) {
    return std::nullopt;
  }

  int64_t now_ms = esp_timer_get_time() / 1000;
  uint32_t elapsed = (now_ms >= self->start_ms_) ? static_cast<uint32_t>(now_ms - self->start_ms_) : 0;

  LedEffectContext ctx{
      .strip = *self->strip_,
      .frame = self->frame_,
      .elapsed_ms = elapsed,
      .brightness = self->brightness_,
      .hue = self->hue_,
  };

  self->effect_->render(ctx);
  self->strip_->refresh();
  self->frame_++;

  return self->effect_->frame_ms;
}

void LedAnimator::on_stop(MainLoopTask<LedAnimator>& task) {
  LedAnimator* self = task.data();
  if (self && self->clear_on_stop_ && self->strip_ && *self->strip_) {
    self->strip_->clear();
  }
}

// --- Built-in Effect Catalog ---
namespace led_effects {

const LedEffect rainbow_comet{"Rainbow Comet", render_rainbow_comet, 33};
const LedEffect rainbow_wave{"Rainbow Wave", render_rainbow_wave, 33};
const LedEffect scanner{"Scanner", render_scanner, 25};
const LedEffect warm_twinkle{"Warm Twinkle", render_warm_twinkle, 33};
const LedEffect ocean_breeze{"Ocean Breeze", render_ocean_breeze, 33};
const LedEffect campfire{"Campfire", render_campfire, 40};
const LedEffect theater_chase{"Theater Chase", render_theater_chase, 90};
const LedEffect aurora{"Aurora", render_aurora, 40};

}  // namespace led_effects

}  // namespace halpp
#endif  // __has_include(<led_strip_types.h>)
