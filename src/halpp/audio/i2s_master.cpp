#include "halpp/audio/i2s_master.hpp"

#include <driver/i2s_std.h>
#include <esp_log.h>
#include <soc/soc_caps.h>
#if SOC_I2S_SUPPORTS_TDM
#include <driver/i2s_tdm.h>
#endif
#if SOC_I2S_SUPPORTS_PDM_RX
#include <driver/i2s_pdm.h>
#endif

#include "halpp/config.hpp"

static constexpr const char TAG[] = "I2S_MASTER";
namespace halpp::audio {

namespace {

using AudioCfg = halpp::config::Audio;

constexpr bool HAS_TX = AudioCfg::PIN_DATA_OUT != GPIO_NUM_NC;
constexpr bool HAS_STD_RX = AudioCfg::PIN_DATA_IN != GPIO_NUM_NC;
constexpr bool HAS_PDM_RX =
    AudioCfg::PIN_PDM_CLK != GPIO_NUM_NC && AudioCfg::PIN_PDM_DATA != GPIO_NUM_NC;
constexpr bool HAS_RX = HAS_STD_RX || HAS_PDM_RX;
constexpr bool IS_FULL_DUPLEX = HAS_TX && HAS_STD_RX;

static_assert(!(HAS_STD_RX && HAS_PDM_RX),
              "Configure either I2S STD/TDM RX (PIN_DATA_IN) or PDM RX (PIN_PDM_CLK/DATA), not both.");
static_assert(!IS_FULL_DUPLEX || AudioCfg::SAMPLE_RATE == AudioCfg::MIC_SAMPLE_RATE,
              "Full-duplex I2SMaster shares LRCK: SAMPLE_RATE and MIC_SAMPLE_RATE must match.");
static_assert(!HAS_PDM_RX || !HAS_TX || AudioCfg::PDM_RX_PORT != AudioCfg::I2S_PORT,
              "PDM RX and STD TX cannot share one I2S port; assign distinct I2S_PORT and PDM_RX_PORT.");
static_assert(AudioCfg::RX_TDM_SLOTS <= 16, "ESP-IDF I2S TDM supports at most 16 slots.");

// Resolves the TX STD slot bit width so TX and RX share an identical BCLK frequency.
// Example: 4-slot 16-bit TDM RX = 64 * fs BCLK -> TX STD uses 2 x 32-bit slots = 64 * fs BCLK
// while still accepting 16-bit PCM samples from Mixer.
// Templated on Cfg so `if constexpr` discards the TDM static_assert when RX_TDM_SLOTS == 0.
template <typename Cfg = AudioCfg>
constexpr i2s_slot_bit_width_t resolve_tx_slot_bit_width() {
  if constexpr (Cfg::TX_SLOT_BIT_WIDTH != I2S_SLOT_BIT_WIDTH_AUTO) {
    return Cfg::TX_SLOT_BIT_WIDTH;
  } else if constexpr (Cfg::RX_TDM_SLOTS > 0) {
    constexpr uint32_t rx_frame_bits =
        Cfg::RX_TDM_SLOTS * static_cast<uint32_t>(Cfg::MIC_BITS_PER_SAMPLE);
    constexpr uint32_t tx_slot_bits = rx_frame_bits / 2;
    static_assert(
        rx_frame_bits % 2 == 0 && (tx_slot_bits == 16 || tx_slot_bits == 24 || tx_slot_bits == 32),
        "Cannot auto-match TX STD slot width to RX TDM BCLK; set TX_SLOT_BIT_WIDTH.");
    return static_cast<i2s_slot_bit_width_t>(tx_slot_bits);
  } else {
    return I2S_SLOT_BIT_WIDTH_AUTO;
  }
}

constexpr uint32_t effective_tx_slot_bits() {
  constexpr i2s_slot_bit_width_t w = resolve_tx_slot_bit_width();
  return (w == I2S_SLOT_BIT_WIDTH_AUTO) ? static_cast<uint32_t>(AudioCfg::BITS_PER_SAMPLE)
                                        : static_cast<uint32_t>(w);
}

static_assert(AudioCfg::RX_TDM_SLOTS == 0 ||
                  (2u * effective_tx_slot_bits() ==
                   AudioCfg::RX_TDM_SLOTS * static_cast<uint32_t>(AudioCfg::MIC_BITS_PER_SAMPLE)),
              "Full-duplex BCLK mismatch: 2 * TX slot width must equal RX_TDM_SLOTS * RX bits.");

static i2s_std_config_t get_std_tx_cfg() {
  constexpr i2s_slot_mode_t tx_slot_mode =
      AudioCfg::SPEAKER_IS_STEREO ? I2S_SLOT_MODE_STEREO : I2S_SLOT_MODE_MONO;
  i2s_std_config_t cfg = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AudioCfg::SAMPLE_RATE),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(AudioCfg::BITS_PER_SAMPLE, tx_slot_mode),
      .gpio_cfg =
          {
              .mclk = AudioCfg::PIN_MCLK,
              .bclk = AudioCfg::PIN_BCK,
              .ws = AudioCfg::PIN_WS,
              .dout = AudioCfg::PIN_DATA_OUT,
              .din = AudioCfg::PIN_DATA_IN,
              .invert_flags = {.mclk_inv = false, .bclk_inv = false, .ws_inv = false},
          },
  };
  cfg.clk_cfg.mclk_multiple = AudioCfg::MCLK_MULTIPLE;
  if constexpr (!AudioCfg::SPEAKER_IS_STEREO) {
    // Duplicate each mono sample onto both Left and Right wire slots so mono DACs (e.g. ES8311)
    // and stereo DACs driven in mono mode receive identical audio on both channels.
    cfg.slot_cfg.slot_mask = I2S_STD_SLOT_BOTH;
  }

  constexpr i2s_slot_bit_width_t tx_slot_width = resolve_tx_slot_bit_width();
  if constexpr (tx_slot_width != I2S_SLOT_BIT_WIDTH_AUTO) {
    // Updating ws_width alongside slot_bit_width keeps WS at a 50% duty cycle in Philips mode.
    cfg.slot_cfg.slot_bit_width = tx_slot_width;
    cfg.slot_cfg.ws_width = static_cast<uint32_t>(tx_slot_width);
  }
  return cfg;
}

#if SOC_I2S_SUPPORTS_TDM
static i2s_tdm_config_t get_tdm_rx_cfg() {
  constexpr uint16_t mask_bits = (AudioCfg::RX_TDM_SLOT_MASK != 0)
                                     ? AudioCfg::RX_TDM_SLOT_MASK
                                     : static_cast<uint16_t>((1u << AudioCfg::RX_TDM_SLOTS) - 1u);

  i2s_tdm_config_t cfg = {
      .clk_cfg = I2S_TDM_CLK_DEFAULT_CONFIG(AudioCfg::MIC_SAMPLE_RATE),
      .slot_cfg =
          I2S_TDM_PHILIPS_SLOT_DEFAULT_CONFIG(AudioCfg::MIC_BITS_PER_SAMPLE, I2S_SLOT_MODE_STEREO,
                                              static_cast<i2s_tdm_slot_mask_t>(mask_bits)),
      .gpio_cfg =
          {
              .mclk = AudioCfg::PIN_MCLK,
              .bclk = AudioCfg::PIN_BCK,
              .ws = AudioCfg::PIN_WS,
              .dout = AudioCfg::PIN_DATA_OUT,
              .din = AudioCfg::PIN_DATA_IN,
              .invert_flags = {.mclk_inv = false, .bclk_inv = false, .ws_inv = false},
          },
  };
  // The default on esp32s3 is SOC_MOD_CLK_PLL_F160M. I2S_CLK_SRC_PLL_240M exists, but maybe is no
  // better.
  // cfg.clk_cfg.clk_src = I2S_CLK_SRC_PLL_240M;

  // I2S_MCLK_MULTIPLE_256 is default and "preferred" for these chips. I2S_MCLK_MULTIPLE_384 is
  // recommended for 24-bit samples. Maybe it works better at frequencies other than 48kHz? Worth
  // testing.
  cfg.clk_cfg.mclk_multiple = AudioCfg::MCLK_MULTIPLE;
  cfg.slot_cfg.total_slot = AudioCfg::RX_TDM_SLOTS;
  return cfg;
}
#endif

static i2s_std_config_t get_std_rx_cfg() {
  constexpr i2s_slot_mode_t rx_slot_mode =
      AudioCfg::MIC_IS_STEREO ? I2S_SLOT_MODE_STEREO : I2S_SLOT_MODE_MONO;
  i2s_std_config_t cfg = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AudioCfg::MIC_SAMPLE_RATE),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(AudioCfg::MIC_BITS_PER_SAMPLE, rx_slot_mode),
      .gpio_cfg =
          {
              .mclk = AudioCfg::PIN_MCLK,
              .bclk = AudioCfg::PIN_BCK,
              .ws = AudioCfg::PIN_WS,
              .dout = AudioCfg::PIN_DATA_OUT,
              .din = AudioCfg::PIN_DATA_IN,
              .invert_flags = {.mclk_inv = false, .bclk_inv = false, .ws_inv = false},
          },
  };
  cfg.clk_cfg.mclk_multiple = AudioCfg::MCLK_MULTIPLE;
  if constexpr (!AudioCfg::MIC_IS_STEREO) {
    // On ESP32-S3 (SOC_I2S_HW_VERSION_2), I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG defaults
    // slot_mask to I2S_STD_SLOT_BOTH even for I2S_SLOT_MODE_MONO, causing RX DMA to capture
    // both Left and Right slots (2x data rate / half-speed playback). Select LEFT slot only.
    cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
  }
  if constexpr (AudioCfg::RX_SLOT_BIT_WIDTH != I2S_SLOT_BIT_WIDTH_AUTO) {
    cfg.slot_cfg.slot_bit_width = AudioCfg::RX_SLOT_BIT_WIDTH;
    cfg.slot_cfg.ws_width = static_cast<uint32_t>(AudioCfg::RX_SLOT_BIT_WIDTH);
  }
  return cfg;
}

EspResult<> init_rx_channel(i2s_chan_handle_t rx_handle) {
  if constexpr (AudioCfg::RX_TDM_SLOTS > 0) {
#if SOC_I2S_SUPPORTS_TDM
    i2s_tdm_config_t cfg = get_tdm_rx_cfg();
    return i2s_channel_init_tdm_mode(rx_handle, &cfg);
#else
    static_assert(AudioCfg::RX_TDM_SLOTS == 0, "Selected target does not support I2S TDM mode.");
    return ESP_ERR_NOT_SUPPORTED;
#endif
  } else {
    i2s_std_config_t cfg = get_std_rx_cfg();
    return i2s_channel_init_std_mode(rx_handle, &cfg);
  }
}

}  // namespace

I2SMaster::I2SMaster() {
  ESP_LOGI(TAG, "I2SMaster constructor");
}

I2SMaster::~I2SMaster() {
}

EspResult<> I2SMaster::retain_tx(i2s_chan_handle_t* out_handle) {
  std::lock_guard<std::mutex> lock(_mutex);
  if constexpr (!HAS_TX) {
    return EspError(ESP_ERR_NOT_SUPPORTED).log(TAG, "I2S TX pin is not configured");
  }
  if (EspError err = maybe_allocate_i2s()) return err;

  if (!_tx_enabled) {
    if (EspError err = i2s_channel_enable(_tx_handle)) {
      maybe_deallocate_i2s();
      return err.log(TAG, "Failed to enable I2S TX channel");
    }
    _tx_enabled = true;
  }

  _tx_refs++;
  *out_handle = _tx_handle;
  return ESP_OK;
}

EspResult<> I2SMaster::retain_rx(i2s_chan_handle_t* out_handle) {
  std::lock_guard<std::mutex> lock(_mutex);
  if constexpr (!HAS_RX) {
    return EspError(ESP_ERR_NOT_SUPPORTED).log(TAG, "I2S RX pin is not configured");
  }
  if constexpr (HAS_PDM_RX) {
    if (EspError err = maybe_allocate_pdm_rx()) return err;
  } else {
    if (EspError err = maybe_allocate_i2s()) return err;
  }

  if (!_rx_enabled) {
    if (EspError err = i2s_channel_enable(_rx_handle)) {
      if constexpr (HAS_PDM_RX) {
        maybe_deallocate_pdm_rx();
      } else {
        maybe_deallocate_i2s();
      }
      return err.log(TAG, "Failed to enable I2S RX channel");
    }
    _rx_enabled = true;
  }

  _rx_refs++;
  *out_handle = _rx_handle;
  return ESP_OK;
}

void I2SMaster::release_tx() {
  std::lock_guard<std::mutex> lock(_mutex);
  if (_tx_refs > 0) {
    _tx_refs--;
    // In full-duplex mode TX is always the BCLK/WS clock master for the RX slave.
    // Keep TX enabled (auto_clear outputs zeros) while RX is still active, and only
    // disable TX once all users have released in maybe_deallocate_i2s().
    if constexpr (!IS_FULL_DUPLEX) {
      if (_tx_refs == 0 && _tx_enabled) {
        i2s_channel_disable(_tx_handle);
        _tx_enabled = false;
      }
    }
  }
  maybe_deallocate_i2s();
}

void I2SMaster::release_rx() {
  std::lock_guard<std::mutex> lock(_mutex);
  if (_rx_refs > 0) {
    _rx_refs--;
    if (_rx_refs == 0 && _rx_enabled) {
      i2s_channel_disable(_rx_handle);
      _rx_enabled = false;
    }
  }
  if constexpr (HAS_PDM_RX) {
    maybe_deallocate_pdm_rx();
  } else {
    maybe_deallocate_i2s();
  }
}

EspResult<> I2SMaster::maybe_allocate_i2s() {
  if (_i2s_allocated) return ESP_OK;

  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(AudioCfg::I2S_PORT, I2S_ROLE_MASTER);
  chan_cfg.auto_clear = true;
  if (EspError err = i2s_new_channel(&chan_cfg, HAS_TX ? &_tx_handle : nullptr,
                                     HAS_STD_RX ? &_rx_handle : nullptr)) {
    return err.log(TAG, "Failed to allocate I2S channel");
  }

  auto cleanup = [this]() {
    if constexpr (HAS_STD_RX) {
      if (_rx_enabled) {
        i2s_channel_disable(_rx_handle);
        _rx_enabled = false;
      }
      if (_rx_handle) {
        i2s_del_channel(_rx_handle);
        _rx_handle = nullptr;
      }
    }
    if (_tx_enabled) {
      i2s_channel_disable(_tx_handle);
      _tx_enabled = false;
    }
    if (_tx_handle) {
      i2s_del_channel(_tx_handle);
      _tx_handle = nullptr;
    }
  };

  // CRITICAL (ESP32-S3 full-duplex hardware constraint):
  // Always initialize TX FIRST (clock master) and RX SECOND (full-duplex slave) up front before
  // either channel is enabled. On ESP32-S3, internal full-duplex slave minimum MCLK/BCLK ratios
  // are TX slave >= 6 vs RX slave >= 4. With MCLK = 256*fs and 4-slot TDM BCLK = 64*fs
  // (ratio = 4), initializing RX first demotes TX to slave (ratio 4 < 6), corrupting TX into
  // full-scale static. Initializing both up front also avoids disabling an active channel
  // mid-stream when the opposite direction starts.
  if constexpr (HAS_TX) {
    i2s_std_config_t cfg = get_std_tx_cfg();
    if (EspError err = i2s_channel_init_std_mode(_tx_handle, &cfg)) {
      cleanup();
      return err.log(TAG, "Failed to initialize I2S TX channel");
    }
  }

  if constexpr (HAS_STD_RX) {
    if (EspError err = init_rx_channel(_rx_handle)) {
      cleanup();
      return err.log(TAG, "Failed to initialize I2S RX channel");
    }
  }

  if constexpr (IS_FULL_DUPLEX) {
    // Enable Master TX immediately so BCLK/WS are continuously driven for the RX slave even when
    // only the microphone is active. auto_clear ensures TX outputs zeros while speaker is idle.
    if (EspError err = i2s_channel_enable(_tx_handle)) {
      cleanup();
      return err.log(TAG, "Failed to enable full-duplex master TX channel");
    }
    _tx_enabled = true;
  }

  _i2s_allocated = true;
  ESP_LOGI(TAG, "I2S allocated (port=%u, full_duplex=%d, TX=master, RX=%s)",
           static_cast<unsigned>(AudioCfg::I2S_PORT), IS_FULL_DUPLEX ? 1 : 0,
           IS_FULL_DUPLEX ? "slave" : (HAS_STD_RX ? "master" : "none"));
  return ESP_OK;
}

void I2SMaster::maybe_deallocate_i2s() {
  if (_tx_refs != 0 || (HAS_STD_RX && _rx_refs != 0)) return;

  if (_i2s_allocated) {
    ESP_LOGI(TAG, "All I2S port %u users released. Tearing down.",
             static_cast<unsigned>(AudioCfg::I2S_PORT));
    if constexpr (HAS_STD_RX) {
      if (_rx_enabled) {
        i2s_channel_disable(_rx_handle);
        _rx_enabled = false;
      }
      if (_rx_handle) {
        i2s_del_channel(_rx_handle);
        _rx_handle = nullptr;
      }
    }
    if (_tx_enabled) {
      i2s_channel_disable(_tx_handle);
      _tx_enabled = false;
    }
    if (_tx_handle) {
      i2s_del_channel(_tx_handle);
      _tx_handle = nullptr;
    }
    _i2s_allocated = false;
  }
}

EspResult<> I2SMaster::maybe_allocate_pdm_rx() {
  if (_pdm_rx_allocated) return ESP_OK;

#if SOC_I2S_SUPPORTS_PDM_RX
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(AudioCfg::PDM_RX_PORT, I2S_ROLE_MASTER);
  if (EspError err = i2s_new_channel(&chan_cfg, nullptr, &_rx_handle)) {
    return err.log(TAG, "Failed to allocate PDM RX I2S channel");
  }

  constexpr i2s_slot_mode_t pdm_slot_mode =
      AudioCfg::MIC_IS_STEREO ? I2S_SLOT_MODE_STEREO : I2S_SLOT_MODE_MONO;
  i2s_pdm_rx_config_t pdm_cfg = {
      .clk_cfg = I2S_PDM_RX_CLK_DEFAULT_CONFIG(AudioCfg::MIC_SAMPLE_RATE),
      .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, pdm_slot_mode),
      .gpio_cfg =
          {
              .clk = AudioCfg::PIN_PDM_CLK,
              .din = AudioCfg::PIN_PDM_DATA,
              .invert_flags = {.clk_inv = false},
          },
  };

  if (EspError err = i2s_channel_init_pdm_rx_mode(_rx_handle, &pdm_cfg)) {
    i2s_del_channel(_rx_handle);
    _rx_handle = nullptr;
    return err.log(TAG, "Failed to initialize PDM RX channel");
  }

  _pdm_rx_allocated = true;
  ESP_LOGI(TAG, "I2S PDM RX allocated (port=%u, rate=%lu Hz, mode=%s)",
           static_cast<unsigned>(AudioCfg::PDM_RX_PORT),
           static_cast<unsigned long>(AudioCfg::MIC_SAMPLE_RATE),
           AudioCfg::MIC_IS_STEREO ? "stereo" : "mono");
  return ESP_OK;
#else
  return EspError(ESP_ERR_NOT_SUPPORTED).log(TAG, "Target does not support I2S PDM RX");
#endif
}

void I2SMaster::maybe_deallocate_pdm_rx() {
  if (_rx_refs != 0) return;

  if (_pdm_rx_allocated) {
    ESP_LOGI(TAG, "All PDM RX users released. Tearing down.");
    if (_rx_enabled) {
      i2s_channel_disable(_rx_handle);
      _rx_enabled = false;
    }
    if (_rx_handle) {
      i2s_del_channel(_rx_handle);
      _rx_handle = nullptr;
    }
    _pdm_rx_allocated = false;
  }
}

}  // namespace halpp::audio