/**
 * @file clock.c
 * @brief system clock source selection shared by every motor image
 */

#include <stdint.h>

#include <stm32f031x6.h>

#include "clock.h"

// Each poll is at least 4 cycles at the 8 MHz HSI the part boots on, so this
// bounds the wait to tens of ms, far above the few ms the crystal needs.
#define HSE_STARTUP_TIMEOUT_LOOPS 100000U

bool clock_source_is_hse = false;

bool clock_select_pll_source_48mhz(void) {
    RCC->CR |= RCC_CR_HSEON;
    for (volatile uint32_t i = 0; i < HSE_STARTUP_TIMEOUT_LOOPS; i++) {
        if (RCC->CR & RCC_CR_HSERDY) {
            clock_source_is_hse = true;
            break;
        }
    }

    if (clock_source_is_hse) {
        // PLL src -> HSE / PREDIV(1) -> 8 MHz
        RCC->CFGR2 = RCC_CFGR2_PREDIV_DIV1;
        RCC->CFGR |= RCC_CFGR_PLLSRC_HSE_PREDIV;
        // PLL mul 6 -> 8 * 6 -> 48 MHz which is the sysclk max
        RCC->CFGR |= RCC_CFGR_PLLMUL6;
    } else {
        RCC->CR &= ~RCC_CR_HSEON;
        // PLL src -> HSI, follows a hard coded /2 div -> 4MHz
        RCC->CFGR |= RCC_CFGR_PLLSRC_HSI_DIV2;
        // PLL mul 12 -> 4 * 12 -> 48 MHz which is the sysclk max
        RCC->CFGR |= RCC_CFGR_PLLMUL12;
    }

    return clock_source_is_hse;
}
