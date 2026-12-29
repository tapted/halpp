#pragma once

#include <cstdint>
#include <span>
#include <string_view>

#include "espbase/main_loop_task.hpp"
#include "halpp/led_strip/led_strip.hpp"

namespace halpp {

class LedStrip;

// --- Single-LED legacy convenience helpers ---
void start_led_rainbow(LedStrip& strip = LedStrip::default_instance());
void start_led_breathe(uint16_t hue, LedStrip& strip = LedStrip::default_instance());
void start_led_flash(uint8_t r, uint8_t g, uint8_t b, bool end_in_on_state = false, int count = 4,
                     LedStrip& strip = LedStrip::default_instance());
void stop_led_effects();

uint16_t rgb_to_hue(uint8_t r, uint8_t g, uint8_t b);

// --- Multi-LED Effects Engine (zero-allocation, MainLoopTask-driven) ---

struct LedEffectContext {
  LedStrip& strip;
  uint32_t frame;       // Monotonic frame counter since effect started
  uint32_t elapsed_ms;  // Milliseconds since effect started
  uint8_t brightness;   // Master brightness cap (0..255)
  uint16_t hue;         // Primary hue (0..359) for hue-tinted effects
};

// Pure per-frame renderer. LedAnimator calls strip.refresh() automatically after render().
using LedEffectFn = void (*)(const LedEffectContext& ctx);

struct LedEffect {
  const char* name;
  LedEffectFn render;
  uint32_t frame_ms = 33;  // Default ~30 FPS
};

// Zero-allocation animator bound to a LedStrip instance.
// Supports running independent animations on multiple strips simultaneously.
class LedAnimator {
 public:
  explicit constexpr LedAnimator(LedStrip& strip, uint8_t brightness = 32, uint16_t hue = 0)
      : strip_(&strip), brightness_(brightness), hue_(hue) {}

  LedAnimator(const LedAnimator&) = delete;
  LedAnimator& operator=(const LedAnimator&) = delete;
  LedAnimator(LedAnimator&&) = delete;
  LedAnimator& operator=(LedAnimator&&) = delete;

  // Starts or switches to an effect immediately (safe to call from main_loop).
  void play(const LedEffect& effect);

  // Stops the running animation and optionally clears the strip.
  void stop(bool clear_strip = true);

  void set_brightness(uint8_t brightness) { brightness_ = brightness; }
  uint8_t brightness() const { return brightness_; }

  void set_hue(uint16_t hue) { hue_ = hue % 360; }
  uint16_t hue() const { return hue_; }

  const LedEffect* current_effect() const { return effect_; }
  bool is_running() const { return task_.running(); }

 private:
  LedStrip* strip_ = nullptr;
  const LedEffect* effect_ = nullptr;
  uint8_t brightness_ = 32;
  uint16_t hue_ = 0;
  uint32_t frame_ = 0;
  int64_t start_ms_ = 0;
  bool clear_on_stop_ = true;

  MainLoopTask<LedAnimator> task_;

  static std::optional<uint32_t> step(MainLoopTask<LedAnimator>& task);
  static void on_stop(MainLoopTask<LedAnimator>& task);
};

// Header-only lookup over a consumer-curated list of effects (preserves linker dead-code
// elimination so unused built-in effects are never pulled into the binary).
constexpr const LedEffect* find_effect(std::span<const LedEffect* const> effects,
                                       std::string_view name) {
  for (const LedEffect* fx : effects) {
    if (fx && name == fx->name) return fx;
  }
  return nullptr;
}

// --- Built-in Multi-LED Effect Catalog (analogous to halpp::beeps / halpp::melodies) ---
// Each effect is an independent symbol; unused effects are stripped by --gc-sections.
namespace led_effects {

extern const LedEffect rainbow_comet;
extern const LedEffect rainbow_wave;
extern const LedEffect scanner;
extern const LedEffect warm_twinkle;
extern const LedEffect ocean_breeze;
extern const LedEffect campfire;
extern const LedEffect theater_chase;
extern const LedEffect aurora;

}  // namespace led_effects

}  // namespace halpp
