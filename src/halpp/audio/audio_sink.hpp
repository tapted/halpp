#pragma once

#include <atomic>
#include <cstdint>
#include <span>

#include "espbase/esp_result.hpp"

namespace halpp::audio {

class Speaker;
class Mixer;

// Read-only view of a cancellation flag. A default-constructed token is never cancelled and marks
// the operation as non-interruptible (e.g. SpeechHandle::speak_blocking()).
class CancelToken {
 public:
  constexpr CancelToken() = default;
  explicit constexpr CancelToken(const std::atomic<bool>& flag) : flag_(&flag) {}

  bool requested() const { return flag_ && flag_->load(std::memory_order_acquire); }
  constexpr bool interruptible() const { return flag_ != nullptr; }

 private:
  const std::atomic<bool>* flag_ = nullptr;
};

// Destination for mono, 16-bit PCM audio streams (used by SpeechHandle, OggReader, etc.).
//
// Producers drive a sink as: begin() -> write()* -> drain() (only if not cancelled) -> end()
// (unless kept warm). Cancellation is checked around every write(); sinks use `cancel` to bound
// their own blocking waits.
class AudioSink {
 public:
  // Preferred PCM sample rate in Hz, or 0 if the sink accepts any native rate (e.g. MixerAudioSink
  // which resamples internally). Producers such as OggReader use this to decide whether to insert
  // a software rate converter.
  virtual uint32_t preferred_sample_rate_hz() const { return 0; }

  // Prepares the sink to accept PCM at `sample_rate_hz`. Must be cheap when already active
  // (keep-warm). On failure the sink must leave itself idle.
  virtual EspResult<> begin(uint32_t sample_rate_hz, uint8_t volume_pct, CancelToken cancel) = 0;

  // Queues `pcm` for playback. Returns false to abort the stream.
  virtual bool write(std::span<const int16_t> pcm, CancelToken cancel) = 0;

  // Lets the tail of a completed stream play out before end() may cut it off.
  virtual void drain(CancelToken cancel) = 0;

  // Releases any audio session held by the sink. Must be idempotent.
  virtual void end() = 0;

 protected:
  constexpr AudioSink() = default;
  ~AudioSink() = default;
  AudioSink(const AudioSink&) = delete;
  AudioSink& operator=(const AudioSink&) = delete;
};

// Plays mono 16-bit PCM directly on a Speaker. If the Speaker is idle, the sink powers the
// optional BoardPower audio rail and starts TX itself (and stops both in end()); a Speaker that
// is already running is left as-is. Applies hardware volume and flushes trailing I2S DMA silence.
class SpeakerAudioSink final : public AudioSink {
 public:
  explicit constexpr SpeakerAudioSink(Speaker& speaker) : speaker_(speaker) {}
  ~SpeakerAudioSink() { end(); }

  uint32_t preferred_sample_rate_hz() const override;
  EspResult<> begin(uint32_t sample_rate_hz, uint8_t volume_pct, CancelToken cancel) override;
  bool write(std::span<const int16_t> pcm, CancelToken cancel) override;
  void drain(CancelToken cancel) override;
  void end() override;

 private:
  Speaker& speaker_;
  bool started_tx_ = false;
  bool audio_powered_ = false;
  uint8_t volume_pct_ = 0;
};

// Mixes mono 16-bit PCM into an already-running Mixer through its own stream (resampled by the
// Mixer), leaving the shared Mixer and Speaker running. `volume_pct` is applied as the stream
// gain (on top of the Mixer's master volume). Implemented in audio_mixer_sink.cpp so builds
// listing halpp sources explicitly only need mixer.cpp when they use this sink.
class MixerAudioSink final : public AudioSink {
 public:
  explicit constexpr MixerAudioSink(Mixer& mixer) : mixer_(mixer) {}
  ~MixerAudioSink() { end(); }

  uint32_t preferred_sample_rate_hz() const override { return 0; }
  EspResult<> begin(uint32_t sample_rate_hz, uint8_t volume_pct, CancelToken cancel) override;
  bool write(std::span<const int16_t> pcm, CancelToken cancel) override;
  void drain(CancelToken cancel) override;
  void end() override;

 private:
  Mixer& mixer_;
  int stream_id_ = -1;
};

}  // namespace halpp::audio

namespace halpp {
using audio::AudioSink;
using audio::CancelToken;
using audio::MixerAudioSink;
using audio::SpeakerAudioSink;
}  // namespace halpp
