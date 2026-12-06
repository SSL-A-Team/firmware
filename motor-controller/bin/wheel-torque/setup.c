/**
 * @file setup.c
 * @author Will Stuckey
 * @brief setup function for the STSPIN32
 * @version 0.1
 * @date 2022-04-10
 *
 * @copyright Copyright (c) 2022
 *
 * Relevant Documents:
 * stm32f031x4/stm32f031x6 reference "stspin reference"
 *      ARM-Based 32-bit MCU with up to 32 Kbyte Flash, 9 timers, ADC and communication interfaces, 2.0 - 3.6V, 106 pages
 * stm32f0x1/stm32f0x2/stm32f0x8 reference "m0 reference"
 *      1004 pages
 *
 */

#include <stm32f031x6.h>

#include "setup.h"
#include "system.h"

// setup_clocks() is built at O0, so each poll is several cycles at 8 MHz HSI:
// this bounds the wait to tens of ms, far above the few ms HSE needs.
#define HSE_STARTUP_TIMEOUT_LOOPS 50000U

bool clock_source_is_hse = false;

void NMI_Handler() {
    NVIC_SystemReset();
}

void HardFault_Handler() {
    NVIC_SystemReset();
}

/**
 * @brief Setup the clock tree
 *
 * Clock tree diagram: pg 14 / 106 of the "stspin reference"
 * Register info: pg 108+ / 1004 of the "m0 reference"
 *
 */
__attribute__((optimize("O0")))
__attribute__((always_inline))
inline void setup_clocks() {
    // start HSI
    RCC->CR |= RCC_CR_HSION;
    RCC->CFGR = 0x00000000;
    RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_CSSON | RCC_CR_HSEBYP | RCC_CR_HSEON);
    RCC->CFGR2 = 0;
    RCC->CFGR3 = 0;
    RCC->CIR = 0;

    // wait for HSI to be stable
    while ((RCC->CR & RCC_CR_HSIRDY) == 0) {
        asm volatile("nop");
    }

    // Prefer the 8 MHz crystal (HSE, PF0/PF1): HSI is only trimmed to ~1%, and
    // measured 0.3-0.5% fast against the control board, which skews the 1 ms
    // loop, the 40 kHz PWM and the UART baud. If the crystal never starts,
    // fall back to HSI so a board with a bad crystal still drives.
    // This runs before main starts the IWDG, so the wait can't trip it.
    RCC->CR |= RCC_CR_HSEON;
    for (uint32_t i = 0; i < HSE_STARTUP_TIMEOUT_LOOPS; i++) {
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
    // turn on the PLL
    RCC->CR |= RCC_CR_PLLON;
    // wait for PLL stability (48 MHz)
    while ((RCC->CR & RCC_CR_PLLRDY) == 0) {
        asm volatile("nop");
    }

    // set flash latency for 48MHz sysclk before we switch the source over
    FLASH->ACR |= FLASH_ACR_LATENCY;
    // enable the prefetch buffer
    FLASH->ACR |= FLASH_ACR_PRFTBE;
    // wait for confirmation (they do this in the HAL)
    while ((FLASH->ACR & FLASH_ACR_LATENCY_Msk) != FLASH_ACR_LATENCY) {
        asm volatile("nop");
    }

    // set sysclk src PLL output (48 MHz)
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    // wait for the system to confirm the source has switched over
    while ((RCC->CFGR & RCC_CFGR_SWS_PLL) != RCC_CFGR_SWS_PLL) {
        asm volatile("nop");
    }

    // Set AHB clock freq to sysclk (48MHz)
    // HPRE -> 1
    RCC->CFGR |= RCC_CFGR_HPRE_0;

    // Set APB clock freq to AHB clk (48MHz)
    // PPRE div -> 1
    RCC->CFGR |= RCC_CFGR_PPRE_0;
    // PPRE mul -> 1
    // ??? dont see this cfg
    // USART1SW src -> PCLK
    RCC->CFGR3 |= RCC_CFGR3_USART1SW_PCLK;

    // LSI enable
    RCC->CSR |= RCC_CSR_LSION;
    // wait for LSI stability (40KHz)
    while ((RCC->CSR & RCC_CSR_LSIRDY) == 0) {
        asm volatile("nop");
    }

    // Set the RTC to use the internal low speed oscillator
    // RTCSEL -> LSI (40Khz)
    RCC->BDCR |= RCC_BDCR_RTCSEL_LSI;

    // HSI14 enable (for ADC)
    // on by default??

    // Setup TIM14 sysclk source
    RCC->CFGR |= RCC_CFGR_MCO_SYSCLK;
    // MCOPRE -> 1
    RCC->CFGR |= RCC_CFGR_MCOPRE_DIV1;

    // https://developer.arm.com/documentation/dui0552/a/cortex-m3-peripherals/system-timer--systick/systick-reload-value-register
    // set source to sysclk (48MHz)
    SysTick->CTRL |= SysTick_CTRL_CLKSOURCE_Msk;
    // timer counts down to fire approximately every 1ms
    SysTick->LOAD = (F_SYS_CLK_HZ / 1000UL);
    // current value set to 0, e.g. no trigger event
    SysTick->VAL = (F_SYS_CLK_HZ / 1000UL) - 1;
    // enable the interrupt
    SysTick->CTRL |= SysTick_CTRL_TICKINT_Msk;
    // enable the counter
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;
}

/**
 * @brief sets up base IO
 *
 */
__attribute__((optimize("O0")))
inline void setup_io() {
    // turn on IO bank clock domains
    RCC->AHBENR |= RCC_AHBENR_GPIOAEN;
    RCC->AHBENR |= RCC_AHBENR_GPIOBEN;
    RCC->AHBENR |= RCC_AHBENR_GPIOCEN;
    RCC->AHBENR |= RCC_AHBENR_GPIOFEN;

    // turn on DMA clock domain
    RCC->AHBENR |= RCC_AHBENR_DMAEN;

    // turn on CRC clock domain
    RCC->AHBENR |= RCC_AHBENR_CRCEN;

    // enable timer 3 source on the peripheral bus
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

    // enable timer 2 source on the peripherial bus
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    // enable timer 1 source on the peripherial bus
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

    // enable timer 16
    RCC->APB2ENR |= RCC_APB2ENR_TIM16EN;

    // enable ADC clock
    RCC->APB2ENR |= RCC_APB2ENR_ADCEN;

    GPIOA->MODER &= ~(GPIO_MODER_MODER5_0 | GPIO_MODER_MODER5_1);  // set input, encoder det
    GPIOA->PUPDR |= (GPIO_PUPDR_PUPDR5_0);                         // pull encoder det high
    GPIOB->MODER &= ~(GPIO_MODER_MODER1_0 | GPIO_MODER_MODER1_1);  // set input, encoder z

    GPIOB->MODER |= GPIO_MODER_MODER6_0;  // set output, Red LED, Err
    GPIOB->MODER |= GPIO_MODER_MODER7_0;  // set output, Green LED, Fw Ready
    GPIOB->MODER |= GPIO_MODER_MODER8_0;  // set output, Yellow LED, Warn

}

/**
 * @brief performs startup system configuration
 *
 */
__attribute__((optimize("O0")))
//__attribute__((always_inline))
void setup() {
    setup_clocks();

    setup_io();
}