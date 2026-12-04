/**
 * @file main.h
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2022-07-10
 * 
 * @copyright Copyright (c) 2022
 * 
 */

#include <math.h>

#pragma once

// version
#define VERSION_MAJOR 0
#define VERSION_MINOR 1
#define VERSION_PATCH 0

// expect cmd packets at 100H Hz (10ms), ticks are currently 1ms per
// timeout ticks equates to 10 consecutive missed packets.
#define COMMAND_PACKET_TIMEOUT_TICKS 100

#define AVDD_V 3.0f

///////////////////////////////////////////
//  current sense amplification network  //
///////////////////////////////////////////

#define CS_AMP_NETWORK_V_TO_I_LINEAR_M 1.432f
#define CS_AMP_NETWORK_V_TO_I_LINEAR_B 0.252f

///////////////////
//  motor model  //
///////////////////

#define DF45_ENC_TICKS_PER_REV 4000
#define DF45_HALL_TRANSITIONS_PER_REV 48
#define DF45_MAX_MOTOR_ROT_PER_M 5260
#define DF45_MAX_MOTOR_ROT_PER_S ((float) DF45_MAX_MOTOR_ROT_PER_M / 60.0f)
#define DF45_MAX_MOTOR_RAD_PER_S (DF45_MAX_MOTOR_ROT_PER_S * 2.0f * (float) M_PI)
#define DF45_RATED_CURRENT 2.36f
#define DF45_TORQUE_TO_CURRENT_LINEAR_M 28.690f
#define DF45_TORQUE_TO_CURRENT_LINEAR_B (-0.0558f)
#define DF45_CURRENT_TO_TORQUE_LINEAR_M 0.03477f
#define DF45_CURRENT_TO_TORQUE_LINEAR_B 0.00242f
#define DF45_RADS_TO_DC_LINEAR_M 0.00144873f
#define DF45_RADS_TO_DC_LINEAR_B 0.0057431f

////////////////////////
//  FILTERING/TUNING  //
////////////////////////

// 1 rotation/sec
#define WHEEL_TURNING_VEL_THRESH_RADS 6.28f
// 90% of the DF45M024053-A(2) rated continuous current (2.36 A), in mA
#define MAX_CURR_WHEEL_NOT_TURNING 2124
// DF45M024053-A(2) peak current in mA (datasheet 7.0 A)
#define DF45_PEAK_CURRENT_MA 7000
// 95% of peak current in mA (the fraction of peak the reference drive design clamps at)
#define MAX_CURR_WHEEL_TURNING (DF45_PEAK_CURRENT_MA * 95 / 100)
// Current allowed while the wheel is (nearly) stalled: the same as turning (the
// reference design has no speed-dependent limit). Bounded by the I2T budget below.
#define MAX_CURR_WHEEL_BOOST MAX_CURR_WHEEL_TURNING
// Wheel velocity loop defaults (P only). The gain scaled from a reference direct-drive
// design (1.100 A/(rad/s); 2.78 kg robot, 32 mm wheels, 0.0369 N*m/A motors) by our
// hardware (2.7 kg, 30 mm wheels, 0.0335 N*m/A), 1.034 A/(rad/s), limit-cycled at the
// current clamp on robot 2 (on the stand and holding still on the floor), so the loop
// runs at a lower hand-set gain and a wider anti-jitter band until it is tuned (test
// plan 1.5).
#define WHEEL_VEL_KP_MA_PER_RADS 300.0f
#define WHEEL_VEL_ANTI_JITTER_RADS 1.57f
// I2T thermal budget above the continuous limit (MAX_CURR_WHEEL_NOT_TURNING), in A^2*s
// (~1 s at 4 A; ~0.29 s at MAX_CURR_WHEEL_TURNING). Once spent, current is limited to
// the continuous limit at any speed until it recovers (~2.5 s at zero current).
// The datasheet gives no peak-current duration or thermal time constant; this is a
// design choice. Long-term mean I^2 is bounded by the continuous limit regardless.
#define CURRENT_I2T_BUDGET_A2S 11.3f
// Allowable control autority by the wheel vel PID as a percentage of the commanded feedforward current
#define MAX_VEL_CONTROL_AUTH 0.50f 


#define ENCODER_IIR_TF_MS 190.0f
// wheel speed low-pass cutoff (1st order); keeps the free-wheel P loop phase margin ~40 deg at kP 100
#define ENCODER_VEL_LPF_HZ 100.0f
#define TORQUE_IIR_TF_MS 0.40f
// #define DC_IIR_TF_MS 0.20f