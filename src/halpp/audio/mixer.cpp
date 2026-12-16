#include "halpp/audio/mixer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <esp_audio_render.h>
#include <esp_gmf_bit_cvt.h>
#include <esp_gmf_ch_cvt.h>
#include <esp_gmf_pool.h>
#include <esp_gmf_rate_cvt.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <numbers>

#include "halpp/audio/speaker.hpp"

#if defined(__GNUC__) && !defined(__clang__)
#define HALPP_MIXER_HOT [[gnu::optimize("O3")]]
#else
#define HALPP_MIXER_HOT
#endif

static constexpr char TAG[] = "GMF_MIXER";
static constexpr uint32_t TONE_SAMPLE_RATE = 12000;  // 12kHz sample rate for tone generation

namespace halpp::audio {

namespace {

// Steady-state Q15 scaling (gain_q15 in [0, 32768]).
// Compiled at -O3 with 4x unrolled 32-bit packed loads/stores when aligned, halving
// PSRAM read traffic (2 samples per 32-bit load) and letting GCC emit Xtensa hardware loops.
HALPP_MIXER_HOT void scale_pcm_q15(int16_t* __restrict dst, const int16_t* __restrict src,
                                   size_t count, int32_t gain_q15) noexcept {
  size_t i = 0;

  if (((reinterpret_cast<uintptr_t>(src) | reinterpret_cast<uintptr_t>(dst)) & 3u) == 0u) {
    const uint8_t* __restrict s8 =
        static_cast<const uint8_t*>(__builtin_assume_aligned(src, 4));
    uint8_t* __restrict d8 = static_cast<uint8_t*>(__builtin_assume_aligned(dst, 4));

    auto scale_pair = [gain_q15](uint32_t w) noexcept -> uint32_t {
      const int32_t lo = static_cast<int16_t>(w);
      const int32_t hi = static_cast<int16_t>(w >> 16);
      const uint32_t slo = static_cast<uint16_t>((lo * gain_q15) >> 15);
      const uint32_t shi = static_cast<uint16_t>((hi * gain_q15) >> 15);
      return slo | (shi << 16);
    };

    const size_t n8 = count & ~size_t{7};
    for (; i < n8; i += 8) {
      uint32_t w0, w1, w2, w3;
      std::memcpy(&w0, s8 + (i + 0) * 2, 4);
      std::memcpy(&w1, s8 + (i + 2) * 2, 4);
      std::memcpy(&w2, s8 + (i + 4) * 2, 4);
      std::memcpy(&w3, s8 + (i + 6) * 2, 4);
      w0 = scale_pair(w0);
      w1 = scale_pair(w1);
      w2 = scale_pair(w2);
      w3 = scale_pair(w3);
      std::memcpy(d8 + (i + 0) * 2, &w0, 4);
      std::memcpy(d8 + (i + 2) * 2, &w1, 4);
      std::memcpy(d8 + (i + 4) * 2, &w2, 4);
      std::memcpy(d8 + (i + 6) * 2, &w3, 4);
    }

    const size_t n2 = count & ~size_t{1};
    for (; i < n2; i += 2) {
      uint32_t w;
      std::memcpy(&w, s8 + i * 2, 4);
      w = scale_pair(w);
      std::memcpy(d8 + i * 2, &w, 4);
    }
  }

  for (; i < count; ++i) {
    dst[i] = static_cast<int16_t>((static_cast<int32_t>(src[i]) * gain_q15) >> 15);
  }
}

// Branchless fixed-point Q15.15 gain ramp: advances g_q30 toward target_q30 by step_q30
// per sample, snapping cleanly to target_q30 and handing any remaining samples to the
// steady-state Q15 path.
HALPP_MIXER_HOT int32_t scale_pcm_ramp_q15(int16_t* __restrict dst, const int16_t* __restrict src,
                                           size_t count, int32_t g_q30, int32_t target_q30,
                                           int32_t step_q30) noexcept {
  const int32_t diff = target_q30 - g_q30;
  const int32_t abs_diff = (diff >= 0) ? diff : -diff;
  const size_t steps_needed =
      static_cast<size_t>((static_cast<int64_t>(abs_diff) + step_q30 - 1) / step_q30);
  const size_t ramp_n = std::min(count, steps_needed);
  const int32_t signed_step = (diff >= 0) ? step_q30 : -step_q30;

  const bool reaches_target = (ramp_n == steps_needed && ramp_n > 0);
  const size_t loop_n = reaches_target ? (ramp_n - 1) : ramp_n;

  for (size_t i = 0; i < loop_n; ++i) {
    g_q30 += signed_step;
    dst[i] = static_cast<int16_t>((static_cast<int32_t>(src[i]) * (g_q30 >> 15)) >> 15);
  }

  if (reaches_target) {
    g_q30 = target_q30;
    const int32_t target_q15 = target_q30 >> 15;
    dst[loop_n] = static_cast<int16_t>((static_cast<int32_t>(src[loop_n]) * target_q15) >> 15);

    const size_t tail = count - ramp_n;
    if (tail > 0) {
      if (target_q15 == 0) {
        std::memset(dst + ramp_n, 0, tail * sizeof(int16_t));
      } else {
        scale_pcm_q15(dst + ramp_n, src + ramp_n, tail, target_q15);
      }
    }
  }

  return g_q30;
}

template <typename Fn>
[[gnu::noinline]] void run_with_stack_fallback(Fn&& fn) {
  constexpr size_t kFallbackSamples = 240;
  alignas(16) int16_t stack_fallback[kFallbackSamples];
  fn(stack_fallback, kFallbackSamples);
}

}  // namespace

static int create_default_pool(esp_gmf_pool_handle_t* pool) {
  *pool = NULL;
  if (esp_gmf_pool_init(pool) != ESP_GMF_ERR_OK) {
    return -1;
  }

  esp_gmf_element_handle_t el = NULL;
  esp_ae_ch_cvt_cfg_t ch_cvt_cfg = DEFAULT_ESP_GMF_CH_CVT_CONFIG();
  esp_gmf_ch_cvt_init(&ch_cvt_cfg, &el);
  esp_gmf_pool_register_element(*pool, el, NULL);

  esp_ae_bit_cvt_cfg_t bit_cvt_cfg = DEFAULT_ESP_GMF_BIT_CVT_CONFIG();
  esp_gmf_bit_cvt_init(&bit_cvt_cfg, &el);
  esp_gmf_pool_register_element(*pool, el, NULL);

  esp_ae_rate_cvt_cfg_t rate_cvt_cfg = DEFAULT_ESP_GMF_RATE_CVT_CONFIG();
  esp_gmf_rate_cvt_init(&rate_cvt_cfg, &el);
  esp_gmf_pool_register_element(*pool, el, NULL);

  // esp_ae_alc_cfg_t alc_cfg = DEFAULT_ESP_GMF_ALC_CONFIG();
  // esp_gmf_alc_init(&alc_cfg, &el);
  // esp_gmf_pool_register_element(*pool, el, NULL);

  // esp_ae_sonic_cfg_t sonic_cfg = DEFAULT_ESP_GMF_SONIC_CONFIG();
  // esp_gmf_sonic_init(&sonic_cfg, &el);
  // esp_gmf_pool_register_element(*pool, el, NULL);
  return 0;
}

static void tone_generator_task_16bit(EspTask<ToneParams>& task) {
  constexpr float pi = static_cast<float>(std::numbers::pi);
  constexpr uint32_t sample_rate = TONE_SAMPLE_RATE;

  ToneParams* params = task.data();
  Mixer* mixer = params->mixer;

  const bool infinite = (params->duration_ms == UINT32_MAX);
  const uint32_t total_samples = infinite ? UINT32_MAX : (params->duration_ms * sample_rate) / 1000;

  // Calculate the chunk size for a 20ms GMF processing period
  constexpr uint32_t chunk_samples = (sample_rate * 20) / 1000;
  int16_t buffer[chunk_samples];

  float phase = 0.0f;
  const float phase_increment = (2.0f * pi * params->frequency) / static_cast<float>(sample_rate);

  uint32_t samples_generated = 0;

  while (!task.is_stop_requested() && mixer->is_running() &&
         (infinite || samples_generated < total_samples)) {
    uint32_t samples_this_chunk = chunk_samples;
    if (!infinite) {
      samples_this_chunk = std::min<uint32_t>(chunk_samples, total_samples - samples_generated);
    }
    // Grab the live volume knob setting at the start of this 20ms chunk
    float current_vol = std::clamp(mixer->get_master_volume() * params->volume, 0.0f, 1.0f);

    for (uint32_t i = 0; i < samples_this_chunk; ++i) {
      // Use single-precision sinf for hardware FPU acceleration
      buffer[i] = static_cast<int16_t>(32767.0f * current_vol * std::sinf(phase));

      phase += phase_increment;
      if (phase >= 2.0f * pi) {
        phase -= 2.0f * pi;
      }
    }

    // Pushing blocks if the renderer is full, keeping pace with I2S
    size_t written = mixer->write_chunk(params->stream_id, buffer, samples_this_chunk);

    // Break early if writing fails (e.g. pipeline was torn down)
    if (written == 0) break;

    samples_generated += samples_this_chunk;
  }

  // End of task scope. Mark stream as free.
  mixer->release_stream(params->stream_id);
}

Mixer::~Mixer() {
  end();
  delete[] streams_;
}

// esp_audio_render_write_cb_t
int Mixer::render_write_cb(uint8_t* pcm, uint32_t len, void* ctx) {
  EspResult<size_t> res = static_cast<Speaker*>(ctx)->write(pcm, len);
  return res ? 0 : -1;  // 0 on success, "others" mean failure.
}

EspResult<> Mixer::begin() {
  if (is_running_) return ESP_OK;
  if (!streams_) {
    streams_ = new Stream[max_streams_];
  }

  if (EspError err = speaker_.start_tx()) {
    return err.log(TAG, "Failed to start speaker");
  }

  if (create_default_pool(&pool_) != 0) {
    speaker_.end_tx();
    return EspError(ESP_FAIL).log(TAG, "Failed to create GMF pool");
  }

  // 2. Configure the Renderer Output
  esp_audio_render_cfg_t cfg = {
      .max_stream_num = max_streams_,
      .out_writer = render_write_cb,
      .out_ctx = &speaker_,
      .out_sample_info =
          {
              .sample_rate = speaker_.config().sample_rate,
              .bits_per_sample = static_cast<uint8_t>(speaker_.config().bits_per_sample),
              .channel = speaker_.config().is_stereo ? uint8_t{2} : uint8_t{1},
          },
      .pool = pool_,
      .process_period{},
      .process_buf_align{}};

  esp_audio_render_create(&cfg, &renderer_);

  for (int i = 0; i < max_streams_; ++i) {
    esp_audio_render_stream_get(renderer_, i, &streams_[i].handle);
    if (streams_[i].handle) {
      // Configure unity GMF mixer weight once before any stream opens (esp_audio_render
      // prohibits changing mixer_gain once running). Dynamic per-stream volume/ramping is
      // applied smoothly in software during write_chunk().
      esp_audio_render_mixer_gain_t mixer_gain = {
          .initial_gain = 1.0f,
          .target_gain = 1.0f,
          .transition_time = 10,
      };
      esp_audio_render_stream_set_mixer_gain(streams_[i].handle, &mixer_gain);
    }
  }

  is_running_ = true;
  ESP_LOGI(TAG, "GMF Audio Render started successfully with %d streams.", (int)max_streams_);
  return ESP_OK;
}

void Mixer::end() {
  if (!is_running_) return;

  stop_tone();

  if (streams_) {
    for (int i = 0; i < max_streams_; ++i) {
      if (streams_[i].handle && streams_[i].in_use) {
        esp_audio_render_stream_close(streams_[i].handle);
        streams_[i].handle = nullptr;
      }
      if (streams_[i].scratch_buf) {
        heap_caps_free(streams_[i].scratch_buf);
        streams_[i].scratch_buf = nullptr;
        streams_[i].scratch_capacity = 0;
      }
    }
  }

  if (renderer_) {
    esp_audio_render_destroy(renderer_);
    renderer_ = nullptr;
  }

  if (pool_) {
    esp_gmf_pool_deinit(pool_);
    pool_ = nullptr;
  }

  is_running_ = false;
}

int Mixer::acquire_stream(bool apply_master_volume, uint32_t sample_rate, uint8_t channels,
                          uint8_t bits_per_sample) {
  if (!is_running_ || !streams_) return -1;

  for (int i = 0; i < max_streams_; ++i) {
    if (!streams_[i].in_use && streams_[i].handle) {
      streams_[i].in_use = true;
      streams_[i].apply_master_volume = apply_master_volume;
      streams_[i].target_gain.store(1.0f, std::memory_order_release);
      streams_[i].ramp_samples.store(0, std::memory_order_release);
      streams_[i].current_gain_q30 = Stream::kUnityGainQ30;

      // Resolve the actual stream parameters (fallback to speaker hardware config if 0)
      uint32_t actual_sample_rate = (sample_rate > 0) ? sample_rate : speaker_.config().sample_rate;
      uint8_t actual_bits_per_sample =
          (bits_per_sample > 0) ? bits_per_sample
                                : static_cast<uint8_t>(speaker_.config().bits_per_sample);
      uint8_t actual_channels = (channels > 0) ? channels : (speaker_.config().is_stereo ? 2 : 1);
      streams_[i].sample_rate = actual_sample_rate;
      streams_[i].channels = actual_channels;

      esp_audio_render_sample_info_t in_info = {
          .sample_rate = actual_sample_rate,
          .bits_per_sample = actual_bits_per_sample,
          .channel = actual_channels,
      };

      // Open the stream with the exact format of your source data!
      esp_audio_render_err_t err = esp_audio_render_stream_open(streams_[i].handle, &in_info);
      if (err == ESP_AUDIO_RENDER_ERR_OK) {
        // Allocate a transient 20 ms 16-byte-aligned scratch buffer for gain scaling
        // (e.g., 3840 B at 48 kHz stereo, 640 B at 16 kHz mono). Freed on release_stream()
        // so idle streams consume zero RAM, while allowing 1 write per 20 ms chunk with
        // zero caller-stack footprint.
        const size_t scratch_samples = std::max<size_t>(
            240, (static_cast<size_t>(actual_sample_rate) / 50) * actual_channels);
        const size_t scratch_bytes = scratch_samples * sizeof(int16_t);
        void* buf = heap_caps_aligned_alloc(16, scratch_bytes,
                                            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!buf) {
          buf = heap_caps_aligned_alloc(16, scratch_bytes, MALLOC_CAP_8BIT);
        }
        streams_[i].scratch_buf = static_cast<int16_t*>(buf);
        streams_[i].scratch_capacity = buf ? scratch_samples : 0;
        return i;
      } else {
        ESP_LOGE(TAG, "Failed to open stream %d: %d", i, err);
        streams_[i].in_use = false;  // Rollback on failure
      }
    }
  }
  return -1;
}

void Mixer::release_stream(int stream_index) {
  if (!is_running_ || !streams_ || stream_index < 0 || stream_index >= max_streams_) return;

  if (streams_[stream_index].handle && streams_[stream_index].in_use) {
    esp_audio_render_stream_flush(streams_[stream_index].handle);
    esp_audio_render_stream_close(streams_[stream_index].handle);
    if (streams_[stream_index].scratch_buf) {
      heap_caps_free(streams_[stream_index].scratch_buf);
      streams_[stream_index].scratch_buf = nullptr;
      streams_[stream_index].scratch_capacity = 0;
    }
    streams_[stream_index].in_use = false;
    streams_[stream_index].target_gain.store(1.0f, std::memory_order_release);
    streams_[stream_index].ramp_samples.store(0, std::memory_order_release);
    streams_[stream_index].current_gain_q30 = Stream::kUnityGainQ30;
  }
}

void Mixer::set_stream_gain(int stream_index, float gain, uint32_t transition_ms) {
  if (!is_running_ || !streams_ || stream_index < 0 || stream_index >= max_streams_) return;
  auto& s = streams_[stream_index];
  if (!s.handle || !s.in_use) return;

  const uint32_t ramp =
      (static_cast<uint64_t>(s.sample_rate) * s.channels * transition_ms) / 1000ULL;
  s.ramp_samples.store(ramp, std::memory_order_release);
  s.target_gain.store(std::clamp(gain, 0.0f, 1.0f), std::memory_order_release);
}

uint32_t Mixer::stream_latency_ms(int stream_index) const {
  if (!is_running_ || !streams_ || stream_index < 0 || stream_index >= max_streams_) return 0;
  const auto& s = streams_[stream_index];
  if (!s.handle || !s.in_use) return 0;
  uint32_t latency_ms = 0;
  if (esp_audio_render_stream_get_latency(s.handle, &latency_ms) != ESP_AUDIO_RENDER_ERR_OK) {
    return 0;
  }
  return latency_ms;
}

size_t Mixer::write_chunk(int stream_index, const int16_t* samples, size_t count) {
  if (!is_running_ || !streams_ || count == 0) return 0;

  bool autorelease_stream = false;
  if (stream_index < 0) {
    stream_index = acquire_stream(true, TONE_SAMPLE_RATE);
    autorelease_stream = true;
  }
  if (stream_index < 0 || stream_index >= max_streams_ || !streams_[stream_index].handle) {
    return 0;
  }

  auto& s = streams_[stream_index];
  const float desired_gain =
      std::clamp(s.target_gain.load(std::memory_order_acquire) *
                     (s.apply_master_volume ? master_volume_ : 1.0f),
                 0.0f, 1.0f);
  const int32_t desired_q30 = std::clamp<int32_t>(
      static_cast<int32_t>(desired_gain * static_cast<float>(Stream::kUnityGainQ30) + 0.5f), 0,
      Stream::kUnityGainQ30);

  esp_audio_render_err_t err = ESP_AUDIO_RENDER_ERR_OK;
  if (desired_q30 == Stream::kUnityGainQ30 && s.current_gain_q30 == Stream::kUnityGainQ30) {
    err = esp_audio_render_stream_write(
        s.handle, const_cast<uint8_t*>(reinterpret_cast<const uint8_t*>(samples)),
        count * sizeof(int16_t));
  } else {
    auto write_scaled = [&](int16_t* const buf, const size_t buf_cap) {
      if (desired_q30 == 0 && s.current_gain_q30 == 0) {
        // Muted steady state: zero scratch buffer once and reuse across sub-chunks.
        std::memset(buf, 0, std::min(buf_cap, count) * sizeof(int16_t));
        size_t offset = 0;
        while (offset < count) {
          const size_t n = std::min(buf_cap, count - offset);
          err = esp_audio_render_stream_write(s.handle, reinterpret_cast<uint8_t*>(buf),
                                              n * sizeof(int16_t));
          if (err != ESP_AUDIO_RENDER_ERR_OK) break;
          offset += n;
        }
      } else if (desired_q30 == s.current_gain_q30) {
        // Steady-state Q15 scaling: hoist gain_q15 once, no ramp atomic or float division.
        const int32_t gain_q15 = desired_q30 >> 15;
        size_t offset = 0;
        while (offset < count) {
          const size_t n = std::min(buf_cap, count - offset);
          scale_pcm_q15(buf, samples + offset, n, gain_q15);
          err = esp_audio_render_stream_write(s.handle, reinterpret_cast<uint8_t*>(buf),
                                              n * sizeof(int16_t));
          if (err != ESP_AUDIO_RENDER_ERR_OK) break;
          offset += n;
        }
      } else {
        // Active gain ramp: fixed-point Q15.15 step, switching to steady-state once reached.
        const uint32_t ramp = s.ramp_samples.load(std::memory_order_acquire);
        const int32_t step_q30 =
            (ramp > 0) ? std::max<int32_t>(
                             1, static_cast<int32_t>(static_cast<uint32_t>(Stream::kUnityGainQ30) /
                                                     ramp))
                       : Stream::kUnityGainQ30;
        const int32_t target_q15 = desired_q30 >> 15;

        size_t offset = 0;
        while (offset < count) {
          const size_t n = std::min(buf_cap, count - offset);
          if (s.current_gain_q30 != desired_q30) {
            s.current_gain_q30 = scale_pcm_ramp_q15(buf, samples + offset, n, s.current_gain_q30,
                                                    desired_q30, step_q30);
          } else if (target_q15 == 0) {
            std::memset(buf, 0, n * sizeof(int16_t));
          } else {
            scale_pcm_q15(buf, samples + offset, n, target_q15);
          }
          err = esp_audio_render_stream_write(s.handle, reinterpret_cast<uint8_t*>(buf),
                                              n * sizeof(int16_t));
          if (err != ESP_AUDIO_RENDER_ERR_OK) break;
          offset += n;
        }
      }
    };

    if (s.scratch_buf) [[likely]] {
      write_scaled(s.scratch_buf, s.scratch_capacity);
    } else {
      // Cold OOM fallback kept out-of-line so write_chunk() reserves zero stack buffer in
      // the normal path.
      run_with_stack_fallback(write_scaled);
    }
  }

  if (autorelease_stream) {
    release_stream(stream_index);
  }

  if (err != ESP_AUDIO_RENDER_ERR_OK) {
    ESP_LOGE(TAG, "Renderer write failed: %d", err);
    return 0;
  }

  return count;
}

void Mixer::play_tone(float frequency, uint32_t duration_ms, float volume) {
  if (!is_running_) return;
  if (speaker_.config().bits_per_sample != 16) {
    ESP_LOGW(TAG, "Tone generation only supports 16-bit samples. Current config: %d",
             speaker_.config().bits_per_sample);
    return;
  }

  stop_tone();

  tone_params_.mixer = this;
  tone_params_.frequency = frequency;
  tone_params_.duration_ms = duration_ms;
  tone_params_.volume = std::clamp(volume, 0.0f, 1.0f);
  tone_params_.stream_id = acquire_stream(false, TONE_SAMPLE_RATE);

  if (tone_params_.stream_id < 0) {
    ESP_LOGW(TAG, "Failed to play tone: No free mixer streams available.");
    return;
  }

  if (EspError err = tone_task_.start({.name = "tone", .stack_size = 4096}, &tone_params_,
                                      tone_generator_task_16bit)) {
    err.log(TAG, "Failed to start tone generation task");
    release_stream(tone_params_.stream_id);
  }
}

void Mixer::stop_tone() {
  tone_task_.reset();
}

void Mixer::stop_and_flush_all() {
  stop_tone();
  if (!is_running_ || !streams_) return;

  for (int i = 0; i < max_streams_; ++i) {
    if (streams_[i].handle) {
      esp_audio_render_stream_flush(streams_[i].handle);
    }
  }
}

}  // namespace halpp::audio

#undef HALPP_MIXER_HOT