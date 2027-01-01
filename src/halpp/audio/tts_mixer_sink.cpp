#include "halpp/audio/mixer.hpp"
#include "halpp/audio/tts.hpp"

namespace halpp::audio {

EspResult<> speak_blocking(Mixer& mixer, const char* text, uint8_t volume_pct) {
  MixerAudioSink sink{mixer};
  return SpeechHandle{sink}.speak_blocking(text, volume_pct);
}

}  // namespace halpp::audio
