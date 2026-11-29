#include "halpp/audio/i2s_master.hpp"

#include <driver/i2s_std.h>
#include <esp_log.h>
#include <soc/soc_caps.h>
#if SOC_I2S_SUPPORTS_TDM
#include <driver/i2s_tdm.h>
#endif

#include "halpp/config.hpp"

static constexpr const char TAG[] = "I2S_MASTER";
namespace halpp::audio {

namespace {

using AudioCfg = halpp::config::Audio;

static_assert(AudioCfg::SAMPLE_RATE == AudioCfg::MIC_SAMPLE_RATE,
              "Full-duplex I2SMaster shares LRCK: SAMPLE_RATE and MIC_SAMPLE_RATE must match.");
static_assert(AudioCfg::RX_TDM_SLOTS <= 16, "ESP-IDF I2S TDM supports at most 16 slots.");

// Resolves the TX STD slot bit width so TX and RX share an identical BCLK frequency.
// Example: 4-slot 16-bit TDM RX = 64 * fs BCLK -> TX STD uses 2 x 32-bit slots = 64 * fs BCLK
// while still accepting 16-bit PCM samples from Mixer.
constexpr i2s_slot_bit_width_t resolve_tx_slot_bit_width() {
  if constexpr (AudioCfg::TX_SLOT_BIT_WIDTH != I2S_SLOT_BIT_WIDTH_AUTO) {
    return AudioCfg::TX_SLOT_BIT_WIDTH;
  } else if constexpr (AudioCfg::RX_TDM_SLOTS > 0) {
    constexpr uint32_t rx_frame_bits =
        AudioCfg::RX_TDM_SLOTS * static_cast<uint32_t>(AudioCfg::MIC_BITS_PER_SAMPLE);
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
  i2s_std_config_t cfg = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AudioCfg::SAMPLE_RATE),
      .slot_cfg =
          I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(AudioCfg::BITS_PER_SAMPLE, AudioCfg::SLOT_MODE),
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
  i2s_std_config_t cfg = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AudioCfg::MIC_SAMPLE_RATE),
      .slot_cfg =
          I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(AudioCfg::MIC_BITS_PER_SAMPLE, AudioCfg::SLOT_MODE),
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
  if (EspError err = maybe_allocate_i2s()) return err;

  if (!_tx_initialized) {
    // If Mic is currently running, briefly disable it to sync hardware clocks safely
    const bool rx_was_running = (_rx_refs > 0);
    if (rx_was_running) i2s_channel_disable(_rx_handle);

    i2s_std_config_t cfg = get_std_tx_cfg();
    if (EspError err = i2s_channel_init_std_mode(_tx_handle, &cfg)) {
      if (rx_was_running) i2s_channel_enable(_rx_handle);
      maybe_deallocate_i2s();
      return err.log(TAG, "Failed to initialize I2S TX channel");
    }
    _tx_initialized = true;

    if (rx_was_running) i2s_channel_enable(_rx_handle);
  }

  _tx_refs++;
  if (_tx_refs == 1) i2s_channel_enable(_tx_handle);
  *out_handle = _tx_handle;
  return ESP_OK;
}

EspResult<> I2SMaster::retain_rx(i2s_chan_handle_t* out_handle) {
  std::lock_guard<std::mutex> lock(_mutex);
  if (EspError err = maybe_allocate_i2s()) return err;

  if (!_rx_initialized) {
    // If Speaker is currently running, briefly disable it to sync hardware clocks safely
    const bool tx_was_running = (_tx_refs > 0);
    if (tx_was_running) i2s_channel_disable(_tx_handle);

    if (EspError err = init_rx_channel(_rx_handle)) {
      if (tx_was_running) i2s_channel_enable(_tx_handle);
      maybe_deallocate_i2s();
      return err.log(TAG, "Failed to initialize I2S RX channel");
    }
    _rx_initialized = true;

    if (tx_was_running) i2s_channel_enable(_tx_handle);
  }

  _rx_refs++;
  if (_rx_refs == 1) i2s_channel_enable(_rx_handle);
  *out_handle = _rx_handle;
  return ESP_OK;
}

void I2SMaster::release_tx() {
  std::lock_guard<std::mutex> lock(_mutex);
  if (_tx_refs > 0) {
    _tx_refs--;
    if (_tx_refs == 0) i2s_channel_disable(_tx_handle);
  }
  maybe_deallocate_i2s();
}

void I2SMaster::release_rx() {
  std::lock_guard<std::mutex> lock(_mutex);
  if (_rx_refs > 0) {
    _rx_refs--;
    if (_rx_refs == 0) i2s_channel_disable(_rx_handle);
  }
  maybe_deallocate_i2s();
}

EspResult<> I2SMaster::maybe_allocate_i2s() {
  if (!_i2s_allocated) {
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(AudioCfg::I2S_PORT, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;
    if (EspError err = i2s_new_channel(&chan_cfg, &_tx_handle, &_rx_handle)) {
      return err.log(TAG, "Failed to allocate I2S channel");
    }
    _i2s_allocated = true;
  }
  return ESP_OK;
}

void I2SMaster::maybe_deallocate_i2s() {
  if (_tx_refs != 0 || _rx_refs != 0) return;

  if (_i2s_allocated) {
    ESP_LOGI(TAG, "All audio users released. Tearing down I2S.");
    i2s_del_channel(_tx_handle);
    i2s_del_channel(_rx_handle);
    _i2s_allocated = false;
    _tx_initialized = false;
    _rx_initialized = false;
    _tx_handle = nullptr;
    _rx_handle = nullptr;
  }
}

}  // namespace halpp::audio