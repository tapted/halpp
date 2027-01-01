#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>

#include "espbase/esp_result.hpp"
#include "halpp/audio/audio_sink.hpp"
#include "halpp/config.hpp"

namespace halpp::audio {

struct OggReadStats {
  size_t pcm_bytes_written = 0;
  bool stopped_by_user = false;
};

struct OggReaderConfig {
  uint8_t volume_pct = halpp::config::Audio::DEFAULT_VOLUME;
  int task_stack_bytes = 40 * 1024;
  int task_priority = 5;
  int task_core = 0;
  // Optional completion callback dispatched on `main_loop`. If null, call wait() to join.
  void (*on_complete)(EspResult<OggReadStats> result, void* ctx) = nullptr;
  void* ctx = nullptr;
};

// Decodes an Ogg Opus stream (from memory, FILE*, file path, or custom read callback) on a
// background GMF worker task and streams mono 16-bit PCM into an AudioSink (SpeakerAudioSink
// or MixerAudioSink), automatically inserting a rate converter only when the sink requires a
// fixed sample rate different from Opus's 48 kHz decode rate.
//
// Lifecycle:
//   - Drives `sink_.begin() -> write()* -> drain() (if not cancelled) -> end()`.
//   - Holds CpuFreqMax and NoLightSleep PM locks while playing.
//   - Safe to destroy or restart from inside `on_complete`.
class OggReader {
 public:
  // Called from the GMF worker task to read encoded Ogg bytes into `dst`.
  // Returns bytes read (>0), 0 on EOF, or <0 on I/O error.
  using ReadCb = int (*)(std::span<uint8_t> dst, void* ctx);

  explicit constexpr OggReader(AudioSink& sink) : sink_(sink) {}
  ~OggReader();

  OggReader(const OggReader&) = delete;
  OggReader& operator=(const OggReader&) = delete;
  OggReader(OggReader&&) = delete;
  OggReader& operator=(OggReader&&) = delete;

  // Streams from an in-memory Ogg Opus buffer (must outlive playback).
  EspResult<> start_from_memory(std::span<const uint8_t> ogg_data, OggReaderConfig cfg = {});

  // Streams from an already-open readable FILE* (caller retains ownership of `file`).
  EspResult<> start_from_file(FILE* file, OggReaderConfig cfg = {});

  // Opens `path` ("rb") and streams from it, closing the file automatically on completion.
  EspResult<> start_from_path(const char* path, OggReaderConfig cfg = {});

  // Streams from a custom byte source callback.
  EspResult<> start(ReadCb read_cb, void* read_ctx, OggReaderConfig cfg = {});

  // Thread-safe / ISR-safe stop request.
  void request_stop();

  // Blocks until active playback completes and returns its final stats/result.
  EspResult<OggReadStats> wait();

  bool is_running() const;
  bool stop_requested() const;

 private:
  struct Session;

  static void on_main_loop_done(void* arg);

  AudioSink& sink_;
  Session* session_ = nullptr;
};

}  // namespace halpp::audio

namespace halpp {
using audio::OggReader;
using audio::OggReaderConfig;
using audio::OggReadStats;
}  // namespace halpp
