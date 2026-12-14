#pragma once

#if __has_include(<esp_lcd_st77916.h>)
#include <esp_err.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_st77916.h>

namespace halpp::display::vendors {

// Vendor initialization config for Waveshare 360x360 round QSPI ST77916 panels
// (shared by ESP32-S3-Touch-LCD-1.85C V2 and ESP32-S3-Knob-Touch-LCD-1.8 — byte-for-byte
// identical init sequence).
extern const st77916_vendor_config_t st77916_waveshare_185c_config;
inline const st77916_vendor_config_t& st77916_waveshare_360x360_config =
    st77916_waveshare_185c_config;

// QSPI MIPI DCS Idle Mode (IDMON 0x39 / IDMOFF 0x38): 8-color low-power display mode.
esp_err_t st77916_qspi_set_idle_mode(esp_lcd_panel_io_handle_t io, bool idle);

// QSPI panel sleep (DISPOFF+SLPIN / SLPOUT+DISPON with 120ms charge-pump settle delay).
esp_err_t st77916_qspi_set_sleep(esp_lcd_panel_io_handle_t io, bool sleep);

}  // namespace halpp::display::vendors
#endif
