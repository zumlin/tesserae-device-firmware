/*
 * JD7601 (EPD037A02) 3.7" 480x720 6-color e-paper driver.
 *
 * Ported from OSPTEK's verified ESP-IDF driver (osptek/devkit-hueleaf_base:
 * screen_driver.c, panel_profile.h, panel_lut.h). Register values, double-reset
 * startup, OTP waveform selection (0x0F, 0x29), and active-low BUSY timings are
 * reproduced verbatim.
 */
#pragma once

#include "panel/epd_panel.h"

extern const epd_driver_t jd7601_spectra6_driver;