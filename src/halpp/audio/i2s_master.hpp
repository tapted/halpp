#pragma once

#include <mutex>

#include "espbase/esp_result.hpp"

struct i2s_channel_obj_t;
typedef struct i2s_channel_obj_t* i2s_chan_handle_t;

namespace halpp::audio {

class I2SMaster {
 public:
  static I2SMaster& instance() {
    static I2SMaster inst;
    return inst;
  }

  // Returns a handle and increments ref count
  EspResult<> retain_tx(i2s_chan_handle_t* out_handle);
  EspResult<> retain_rx(i2s_chan_handle_t* out_handle);

  // Decrements ref count and tears down if 0
  void release_tx();
  void release_rx();

 private:
  I2SMaster();
  ~I2SMaster();

  EspResult<> maybe_allocate_i2s();
  void maybe_deallocate_i2s();
  EspResult<> maybe_allocate_pdm_rx();
  void maybe_deallocate_pdm_rx();

  std::mutex _mutex;
  int _tx_refs = 0;
  int _rx_refs = 0;

  bool _i2s_allocated = false;
  bool _pdm_rx_allocated = false;
  bool _tx_enabled = false;
  bool _rx_enabled = false;

  i2s_chan_handle_t _tx_handle = nullptr;
  i2s_chan_handle_t _rx_handle = nullptr;
};

}  // namespace halpp::audio