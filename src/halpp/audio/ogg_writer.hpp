#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>

#include "espbase/esp_result.hpp"
#include "espbase/heap_buffer.hpp"

namespace halpp::audio {

class Microphone;

struct OggWriteStats {
  uint32_t duration_ms = 0;
  size_t pcm_bytes = 0;
  size_t ogg_bytes = 0;
  bool stopped_by_user = false;
};

struct OggWriterConfig {
  uint32_t max_duration_ms = 60000;
  int bitrate_bps = 40000;           // Valid Opus bitrate range at 24 kHz: [40000, 384000]
  int task_stack_bytes = 40 * 1024;  // Headroom for libopus stack alloca
  int task_priority = 5;
  int task_core = 0;
  // Optional completion callback dispatched on `main_loop`. If null, call wait() to join.
  void (*on_complete)(EspResult<OggWriteStats> result, void* ctx) = nullptr;
  void* ctx = nullptr;
};

// Encodes mono 16-bit PCM from a halpp::audio::Microphone into an Ogg Opus stream on a
// background GMF worker task, hiding all GMF pipeline/codec/EOS details.
//
// Lifecycle:
//   - If `!mic.is_running()`, OggWriter powers the optional BoardPower audio rail, calls
//     `mic.start_rx()`, and tears both down on completion/destruction. If `mic` is already
//     running, its lifecycle is left to the caller.
//   - Holds CpuFreqMax and NoLightSleep PM locks while recording.
//   - Safe to destroy or restart from inside `on_complete`.
class OggWriter {
 public:
  // Called from the GMF worker task for each muxed Ogg chunk. Return false to abort with error.
  using WriteCb = bool (*)(std::span<const uint8_t> data, void* ctx);

  explicit constexpr OggWriter(Microphone& mic) : mic_(mic) {}
  ~OggWriter();

  OggWriter(const OggWriter&) = delete;
  OggWriter& operator=(const OggWriter&) = delete;
  OggWriter(OggWriter&&) = delete;
  OggWriter& operator=(OggWriter&&) = delete;

  // Records into a caller-owned HeapBuffer (grown dynamically up to `max_bytes` using `alloc_caps`,
  // then trimmed to exact `ogg_bytes` on completion).
  EspResult<> start_to_buffer(HeapBuffer<uint8_t>& out_buf, size_t max_bytes, uint32_t alloc_caps,
                              OggWriterConfig cfg = {});

  // Records directly to an already-open writable FILE* (caller retains ownership of `file`).
  EspResult<> start_to_file(FILE* file, OggWriterConfig cfg = {});

  // Records to a custom byte sink callback.
  EspResult<> start(WriteCb write_cb, void* write_ctx, OggWriterConfig cfg = {});

  // Thread-safe / ISR-safe stop request. Emits clean EOS so the Ogg muxer flushes its final page.
  void request_stop();

  // Blocks until the active recording completes and returns its final stats/result.
  EspResult<OggWriteStats> wait();

  bool is_running() const;
  bool stop_requested() const;

 private:
  struct Session;

  static void on_main_loop_done(void* arg);

  Microphone& mic_;
  Session* session_ = nullptr;
};

}  // namespace halpp::audio

namespace halpp {
using audio::OggWriter;
using audio::OggWriterConfig;
using audio::OggWriteStats;
}  // namespace halpp
