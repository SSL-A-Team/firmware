/**
 * @file clock.h
 * @brief system clock source selection shared by every motor image
 */

#pragma once

#include <stdbool.h>

// true once clock_select_pll_source_48mhz() put the PLL on the 8 MHz crystal,
// false if it fell back to HSI
extern bool clock_source_is_hse;

/**
 * @brief Pick the PLL input and multiplier for a 48 MHz sysclk.
 *
 * Prefers the 8 MHz crystal (HSE, PF0/PF1): HSI is only trimmed to ~1%, and was
 * measured 0.3-0.5% fast against the control board, which skews the 1 ms loop,
 * the 40 kHz PWM and the UART baud. If the crystal doesn't start, falls back to
 * HSI / 2 * 12 so a board with a bad crystal still drives.
 *
 * Call with HSI running as sysclk and the PLL off, before enabling the PLL. The
 * crystal wait is bounded at tens of ms; call it before the IWDG is started.
 *
 * @return true if the PLL source is HSE
 */
bool clock_select_pll_source_48mhz(void);
