#pragma once

#if __has_include(<esp_lcd_st77916.h>)
#include <esp_lcd_st77916.h>

namespace halpp::display::vendors {

// Vendor initialization config for the Waveshare ESP32-S3-Touch-LCD-1.85C (360x360 QSPI ST77916).
// Non-const to match esp_lcd_panel_dev_config_t::vendor_config (void*); the init table itself is
// stored in .rodata.
extern st77916_vendor_config_t st77916_waveshare_185c_config;

}  // namespace halpp::display::vendors
#endif
