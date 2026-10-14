#pragma once

#include <algorithm>

// Minimum LCD pixel clock after an underrun, shared by DU and 16-gray updates.
static const int EPDIY_LCD_PCLK_FALLBACK_MIN_MHZ = 10;
// Use 20 MHz for 16-gray updates; underruns still trigger a step-down.
static const int EPDIY_GC16_TARGET_LCD_PCLK_MHZ = 20;
// Cap the default DU pixel clock at 20 MHz.
static const int EPDIY_MONO_STABLE_LCD_PCLK_MHZ = 20;

static inline int epdiy_lcd_pclk_for_stable_mono(int default_pclk_mhz) {
  if (default_pclk_mhz <= 0) {
    return default_pclk_mhz;
  }

  return std::min(default_pclk_mhz, EPDIY_MONO_STABLE_LCD_PCLK_MHZ);
}

static inline int epdiy_lcd_pclk_for_refresh_mode(int  default_pclk_mhz,
                                                  bool gc16_enabled) {
  if (default_pclk_mhz <= 0 || !gc16_enabled) {
    return default_pclk_mhz;
  }

  return std::min(default_pclk_mhz, EPDIY_GC16_TARGET_LCD_PCLK_MHZ);
}
