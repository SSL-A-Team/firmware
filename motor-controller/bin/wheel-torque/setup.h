/**
 * @file setup.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2022-04-10
 * 
 * @copyright Copyright (c) 2022
 * 
 */

#pragma once

#include <stdbool.h>

// true once setup_clocks() has the PLL on the 8 MHz crystal, false if it fell
// back to HSI
extern bool clock_source_is_hse;

void setup();

void setup_clocks();
void setup_io();
void setup_uart();