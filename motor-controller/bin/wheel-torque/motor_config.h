#pragma once

#define MOTOR_POLE_PAIRS 8U
#define INVERT_MOTOR_DIRECTION false

// Model-based current observer constants (see CURRENT_SENSING_INVESTIGATION.md).
// Nanotec DF45M024053-A2: Ke = 0.0335 V*s/rad = 3.35 mV per deci-rad/s.
// 3.35 * 256 = 858 in UQ8.8.
#define MOTOR_KE_MV_PER_DRAD_Q8 858U
// Total loop resistance during the active vector (motor-controller v1.1 BOM):
//   0.800 windings (line-to-line, datasheet +-10%) + 2 * 0.007 STL90N10F7 R_DS(on)
//   + 0.050 shunt (2x 100 mohm in parallel) = 0.864 ohm.
// Note this drifts with winding temperature (copper +0.39%/degC), which the
// observer does not currently compensate.
#define MOTOR_R_LOOP_MOHM 864U

// Current-mode voltage cap (6step_current.c). Independent of the current
// measurement, the voltage the current loop applies is limited to what the motor
// model says drives the allowed current:
//   V_cap = R_loop * I_allow + Ke * |w|    (back-EMF subtracted instead when the
//                                           rotor turns against the command)
//   I_allow = |I_cmd| * (100 + HEADROOM_PCT) / 100 + MARGIN_MA
// With working current sensing the loop needs at most R*I + back-EMF (plus L di/dt
// in transients), so the cap does not bind. If sensing reads low, the motor current
// stays near I_allow instead of climbing to stall current (25.2 V / 0.864 ohm ~ 29 A).
// Headroom covers model error, all in the direction of more current than modeled:
//   - winding resistance -10% (datasheet tolerance)     -> +10% current
//   - Ke -KE_TOL_PCT (applied to the back-EMF term)
//   - hall speed estimate lag while decelerating, ~0.3 A at play speeds
//   - L di/dt during current steps (0.33 mH): 0.86 V of headroom at 2 A allows ~2.6 A/ms
// A hot winding has more resistance, which only lowers the current.
#define CURRENT_MODE_VOLTAGE_CAP_HEADROOM_PCT 25U
#define CURRENT_MODE_VOLTAGE_CAP_MARGIN_MA 500U
#define CURRENT_MODE_VOLTAGE_CAP_KE_TOL_PCT 10U

// TEST ONLY - voltage cap validation (controls test plan, safety section): makes
// the current sense read CS_FAULT_INJECT_PCT percent of the real current, so the
// current loop over-drives and only the voltage cap limits the motor current.
// Never flash this to a robot outside that test.
// #define CS_FAULT_INJECT_PCT 50U
#ifdef CS_FAULT_INJECT_PCT
#warning "CS_FAULT_INJECT_PCT is set: current sensing deliberately reads low (test build)"
#endif
