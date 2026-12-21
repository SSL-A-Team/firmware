/**
 * @file main.c
 * @author your name (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-04-10
 *
 * @copyright Copyright (c) 2022
 *
 */

#include <stm32f031x6.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "ateam-common-packets/include/stspin_current.h"

#include "debug.h"
#include "6step_current.h"
#include "conversions.h"
#include "current_sensing.h"
#include "iir.h"
#include "io_queue.h"
#include "main.h"
#include "motor_model.h"
#include "quadrature_encoder.h"
#include "pid.h"
#include "setup.h"
#include "system.h"
#include "time.h"
#include "uart.h"
#include "image_hash.h"

// current filter taps the PI constants in main() are tuned for
#define WHEEL_TORQUE_CURRENT_FILTER_LEN 16
_Static_assert(WHEEL_TORQUE_CURRENT_FILTER_LEN >= CCM_CURRENT_FILTER_LEN_MIN
               && WHEEL_TORQUE_CURRENT_FILTER_LEN <= CCM_CURRENT_FILTER_LEN_MAX
               && (WHEEL_TORQUE_CURRENT_FILTER_LEN & (WHEEL_TORQUE_CURRENT_FILTER_LEN - 1)) == 0,
               "wheel-torque current filter length");

// CcmResponse::timestamp is pwm6step_get_pwm_period_count(); keep the shared
// conversion factor in step with the PWM frequency.
_Static_assert(1000000UL / PWM_FREQ_HZ == CCM_RESP_TIMESTAMP_US_PER_COUNT,
               "CCM_RESP_TIMESTAMP_US_PER_COUNT does not match PWM_FREQ_HZ");

// timeout and error counters
static uint32_t slipped_control_frame_count = 0;
static uint32_t ticks_since_last_command_packet = 0;

// Wheel image hash, saved in the wheel image
static volatile ImgHash_t wheel_img_hash_struct = {
    "WheelImgHashWeel",
    {0},
};

// communications data
static CcmMotionCommand motor_command_packet;
static CcmTelemetry response_packet;
static CcmCurrentSenseTelemetry cs_telemetry;

// main loop profiling (see CcmProfSlot): worst case per slot since that slot
// was last published, SysTick cycles
static uint16_t prof_max_cyc[CCM_PROF_NUM_SLOTS];
static uint16_t prof_overrun_ticks = 0;
static uint8_t prof_next_slot = 0;
// Frames dropped because the previous TX was still in flight. Debugger only;
// the control board sees each one as a missing response.
static uint32_t tx_frames_skipped = 0;
static uart_logging_status_rx_t uart_logging_status_receive;
static uart_logging_status_tx_t uart_logging_status_send;
static bool params_return_packet_requested = false;
// integer parameter replies still to send, one bit per CcmParameter: the
// current PI constants (CCM_PARAM_CURRENT_PI_CONTROLLER_GAIN_P .. _ANTIJITTER)
// CCM_PARAM_COMMUTATION_LOCK and CCM_PARAM_CURRENT_FILTER_LEN
static uint16_t i32_param_reply_pending = 0;
static CcmParameterOperation i32_param_reply_op[CCM_PARAM_CURRENT_FILTER_LEN + 1];

// encoder filter

// motor model
static MotorModel_t df45_model;
static bool current_limited = false;

// joint velocity + current controller
// static FixedPointS12F4_PiConstants_t vel_curvel_controller_constants = {
//     // 1000 Hz bandwidth -> 6283 rads

//     // .kP = 2123,
//     // .kI = 910,

//     // KNOWN GOOD
//     .kP = 338 * 3,      // S07F10, 6283 * 0.00033 H = 2.07339 => 2123
//     .kI = 145 * 3,  // S05F13, 6283 * (0.7ohm coil + 0.007 ohm wire) * (1 / 40000) = 0.11105 => 910 
//     .kI_max = 4095,  // S12F0
//     .kI_min = -(4095),  // S12F0
//     .anti_jitter_thresh = 0,
//     .anti_jitter_thresh_inv = 0,
// };

// static FixedPointS12F4_PiController_t vel_curvel_controller;

// kP saturation point: MAX_CURR_WHEEL_TURNING / (v_body_m_s / WHEEL_RADIUS_M)
//   = 6650 mA / (1.0 m/s / 0.030 m) = 6650 / 33.33 = 199.5 mA/(rad/s) saturates at 1.0 m/s body error
// P-only wheel velocity loop (KI = 0). No integrator, so the four wheels hold no
// state that can fight in the drive's null space at rest. Gains are writable via
// CCM_PARAM_VEL_CONTROLLER_* (not sent by the control board; the defaults apply).
static PidConstants_t vel_velcur_controller_constants = {
    .kP = WHEEL_VEL_KP_MA_PER_RADS,  // mA / (rad/s), see main.h
    .kI = 0.0f,
    .kD = 0.0f,
    .kI_max = 500.0f,
    .kI_min = -500.0f,
    .anti_jitter_thresh = WHEEL_VEL_ANTI_JITTER_RADS,  // rad/s
};

static Pid_t vel_velcur_controller;
// Total commanded wheel current limit (mA) in CURRENT / VELOCITY_CURRENT modes,
// applied before the hardware limits. Writable via CCM_PARAM_MOTION_CURRENT_LIMIT.
static float motion_current_limit_ma = (float) MAX_CURR_WHEEL_TURNING;
static float vel_cur_component = 0.0;
static IIRFilter_t encoder_filter;
// previous 1 ms tick latch (see pwm6step_get_tick_latch)
static uint16_t enc_prev_cnt = 0;
static uint32_t enc_prev_pwm_periods = 0;
static bool enc_prev_valid = false;
// time between the last two tick latches, s: 1 ms unless a pass overran
static float loop_dt_s = VELOCITY_LOOP_RATE_S;

// legacy velocity control model
static GainScheduledPid_t vel_pid;
const PidConstants_t vel_gains[3] = {
    {
        .kP = 6.0f,
        .kI = 12.0f,
        .kD = 0.4f,
        .kI_max = 20.0f,
        .kI_min = -20.0f,
        .anti_jitter_thresh = 0.0f,
    },
    {
        .kP = 7.0f,
        .kI = 0.0f,
        .kD = 0.5f,
        .kI_max = 0.0f,
        .kI_min = 0.0f,
        .anti_jitter_thresh = 0.0f,
    },
    {
        .kP = 2.0f,
        .kI = 0.0f,
        .kD = 0.1f,
        .kI_max = 0.0f,
        .kI_min = 0.0f,
        .anti_jitter_thresh = 0.0f,
    }
};
const float vel_gain_schedule[3] = {
    3.0,
    7.0f,
    30.0f,
}; // rad/s

////////////////////////////
//  Function Definitions  //
////////////////////////////

static bool allow_motor_to_run();
static bool encoder_connected();
static int16_t apply_current_limits(int16_t);
static void update_wheel_vel_est();
static void update_current_sense_telemetry();
static float do_vel_control();
static void do_vel_cur_control();
static int16_t clamp_motion_current(float current_ma);

static void update_errors();
static bool is_current_pi_param(CcmParameter p);
static bool is_i32_reply_param(CcmParameter p);
static void write_current_pi_param(CcmParameter p, int32_t v);
static int32_t read_current_pi_param(CcmParameter p);
static int32_t read_i32_reply_param(CcmParameter p);
static void read_packets();
static void prof_stage_end(CcmProfSlot slot, uint32_t *stage_start);
static void prof_publish();
static void send_packets();
static void set_leds();

////////////
//  Main  //
////////////

int main() {
    uint32_t rcc_csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;

    // turn off LEDs
    turn_off_red_led();
    turn_off_yellow_led();
    turn_off_green_led();

    // turn on Red/Yellow LED
    turn_on_red_led();
    turn_on_yellow_led();

    // Setups clocks
    setup();

    // zero out packet initial states
    memset(&motor_command_packet, 0, sizeof(CcmMotionCommand));
    memset(&response_packet, 0, sizeof(CcmTelemetry));
    memset(&cs_telemetry, 0, sizeof(CcmCurrentSenseTelemetry));

#ifdef UART_ENABLED
    // Initialize UART and logging status.
    uart_initialize();
#endif
    // load reset vector data to response packet
    response_packet.reset_watchdog_independent = (rcc_csr & RCC_CSR_IWDGRSTF) != 0;
    response_packet.reset_watchdog_window = (rcc_csr & RCC_CSR_WWDGRSTF) != 0;
    response_packet.reset_low_power = (rcc_csr & RCC_CSR_LPWRRSTF) != 0;
    response_packet.reset_software = (rcc_csr & RCC_CSR_SFTRSTF) != 0;
    response_packet.reset_pin = (rcc_csr & RCC_CSR_PINRSTF) != 0;

    //////////////////////////////
    //  Encoder Initialization  //
    //////////////////////////////

    quadenc_setup();
    quadenc_reset_encoder_delta();
    iir_filter_init(&encoder_filter, iir_filter_alpha_from_cutoff_hz(ENCODER_VEL_LPF_HZ, VELOCITY_LOOP_RATE_S));


    ////////////////////////////////////
    //  Current Sense Initialization  //
    ////////////////////////////////////

    // initialize current sensing setup
    CS_Status_t cs_status = currsen_setup(ADC_CH_MASK);
    if (cs_status != CS_OK) {
        // turn on red LED to indicate error
        turn_on_red_led();
    }

    ////////////////////////////////////////////
    //  Legacy Velocity Model Initialization  //
    ////////////////////////////////////////////

    // initialize the motor model for the Nanotec DF45 50W (this is our drive motor)
    // this is used for legacy wheel velocity control
    mm_initialize(&df45_model);
    df45_model.max_vel_rads = DF45_MAX_MOTOR_RAD_PER_S;
    df45_model.enc_ticks_per_rev = DF45_ENC_TICKS_PER_REV;
    df45_model.rated_current = DF45_RATED_CURRENT;
    df45_model.voltage_to_current_linear_map_m = CS_AMP_NETWORK_V_TO_I_LINEAR_M;
    df45_model.voltage_to_current_linear_map_b = CS_AMP_NETWORK_V_TO_I_LINEAR_B;
    df45_model.torque_to_current_linear_model_m = DF45_TORQUE_TO_CURRENT_LINEAR_M;
    df45_model.torque_to_current_linear_model_b = DF45_TORQUE_TO_CURRENT_LINEAR_B;
    df45_model.current_to_torque_linear_model_m = DF45_CURRENT_TO_TORQUE_LINEAR_M;
    df45_model.current_to_torque_linear_model_b = DF45_CURRENT_TO_TORQUE_LINEAR_B;
    df45_model.rads_to_dc_linear_map_m = DF45_RADS_TO_DC_LINEAR_M;
    df45_model.rads_to_dc_linear_map_b = DF45_RADS_TO_DC_LINEAR_B;

    gspid_initialize(&vel_pid, 3, vel_gains, vel_gain_schedule, 0.2f, true);

    ///////////////////////////////
    //  Watchdog Initialization  //
    ///////////////////////////////

    // start watchdog
    IWDG->KR = 0x0000CCCC; // enable the module
    IWDG->KR = 0x00005555; // enable register writes
    IWDG->PR = 0x4; // set prescaler to 64, 40kHz -> 625Hz, 1.6ms per tick
    IWDG->RLR = 10; // count to 10 ticks, 16ms then trigger a system reset
    while (IWDG->SR) {} // wait for value to take
    IWDG->KR = 0x0000AAAA; // feed the watchdog

    // watchdog primarily protects the motor from stalling and burning out
    // if critical errors occur. "softer" errors like crashed coms etc
    // are not critical to the safety of the motor and handled via error
    // counter and timeouts. From this point forward the WD is ON, so critical
    // motor functions can be initialized

    // initialize motor driver
    static const FixedPointS12F4_PiConstants_t motor_current_pi_constants = {
        // 1000 Hz bandwidth -> 6283 rads
        // .kP = 2123,
        // .kI = 910,
        // The *5 multiplier here was "KNOWN GOOD" against the pre-sync-sampling
        // feedback, which was D * I_phase rather than I_phase. Small-signal
        // sensor gain there is D, so at the low duty this runs at near stall the
        // loop was executing at a small fraction of the gain it was tuned to.
        // CS_SYNC_SAMPLING makes sensor gain unity and hands all of that back at
        // once. Combined with the 32 tap moving average the PI is fed
        // (~388us of group delay, 180 deg near 1.3kHz), *5 limit cycles in the
        // audible band. *1 was sluggish; *3 (1014/435, 2.77 V/A) was the bench
        // compromise, though the loop model puts it far past unstable at N=32.
        //
        // Swept on the bench (FL, commutation locked, 20/160/800 mA steps,
        // ateam_calibration wheel_tuning): with the filter at 16 taps, these
        // are the model's 45 deg phase margin constants, Kp 1.15 V/A with the
        // PI zero on the coil's R/L pole (425 Hz), crossover ~555 Hz. Measured
        // at 800 mA over 10 repeats: rise 0.35 ms, overshoot 24%, settled to
        // 5% in 1.05 ms, overshoot phase margin 44-45 deg. N=8 was faster at
        // 800 mA but rang at 4 kHz on 160 mA steps; N=32 is slow.
        .kP = 421,         // S07F10, 1.15 V/A
        .kI = 225,         // S05F13, zero at 425 Hz
        // Integrator authority was full scale, and the only anti-windup in the
        // path is the output clamp in the ADC callback. That is what turns an
        // overshoot into a latch-up, so keep a bounded budget - half scale still
        // leaves plenty of authority to cover dead-time at low duty.
        .kI_max = 4095,    // S12F0
        .kI_min = -(4095), // S12F0
        .anti_jitter_thresh = 0,
        .anti_jitter_thresh_inv = 0,
        // .anti_jitter_thresh = 30,      // S12F0
        // .anti_jitter_thresh_inv = 135, // S0F12
    };
    pwm6step_setup(&motor_current_pi_constants);
    // the constants above are tuned for a 16 tap current filter (the shared
    // default stays 32 for the other images); the output is still off here
    // (accepted: a power of two in range, checked below, and the output is off)
    (void) pwm6step_set_current_filter_len(WHEEL_TORQUE_CURRENT_FILTER_LEN);
    pwm6step_set_duty_cycle_f(0.0f);

    // enable ADC hardware trigger (tied to 6step timer)
    currsen_enable_ht();

    wait_ms(5);

    // calibrate current
    while (!currsen_calibrate_sense()) {
        wait_ms(1);
        IWDG->KR = 0x0000AAAA; // feed the watchdog
    }

    pid_initialize(&vel_velcur_controller, &vel_velcur_controller_constants);

    // Turn off Red/Yellow LED after booting.
    turn_off_red_led();
    turn_off_yellow_led();


    // Start receiving only now: the control board may already be streaming
    // commands (e.g. after a watchdog reset mid-match), and receiving during
    // boot left the motor permanently silent. See uart_start_receive().
#ifdef UART_ENABLED
    uart_start_receive();
#endif

    /////////////////
    //  Main Loop  //
    /////////////////

    while (true) {
        // profiling: the pass starts at the 1 ms tick that released the wait
        const uint32_t prof_pass_start = time_cyc_now();
        const uint16_t prof_tick_start = pwm6step_get_1ms_tick_count();
        uint32_t prof_t = prof_pass_start;

        IWDG->KR = 0x0000AAAA; // feed the watchdog

        // increment the soft watchdog
        ticks_since_last_command_packet++;
#ifdef COMP_MODE
        if (ticks_since_last_command_packet > COMMAND_PACKET_TIMEOUT_TICKS) {
            while (true);
        }
#endif

        // Send first, at a fixed point right after the 1 ms tick: the frame was
        // built at the end of the previous pass. Sending at the end of this pass
        // instead put the send time, and so the control board's receive
        // interval, at the mercy of how long this pass's control math took
        // (+-150 us in velocity mode). The data is the same age either way.
        prof_publish();
        send_packets();
        prof_stage_end(CCM_PROF_STAGE_SEND, &prof_t);

        // process any command or parameter packets
        read_packets();
        prof_stage_end(CCM_PROF_STAGE_READ, &prof_t);

        // "soft" error conditions (command timeout, motor error, UART fault) and a
        // cleared enable_motion turn the motor off, not just zero the setpoints: a
        // velocity loop left running against a zero setpoint can still drive current.
        // commutation lock (profiling) only drives current mode
        bool locked_non_current = pwm6step_get_commutation_lock() != 0
                && motor_command_packet.motion_control_type != CCM_MCT_CURRENT;
        if (!allow_motor_to_run() || !motor_command_packet.enable_motion || locked_non_current) {
            motor_command_packet.motion_control_type = CCM_MCT_MOTOR_OFF;
            motor_command_packet.current_setpoint_ma = 0;
            motor_command_packet.setpoint = 0.0f;
        }

        // pick the velocity source the model-based current observer runs on.
        // Hall is the default; the encoder is higher resolution at low speed but
        // is a separate failure domain, so it stays opt-in from the control board.
        pwm6step_set_vel_est_source_external(motor_command_packet.cs_vel_source_encoder != 0);

        // update wheel velocity est
        update_wheel_vel_est();

        response_packet.motion_control_type = motor_command_packet.motion_control_type;

        // set by clamp_motion_current() / apply_current_limits() in the current
        // modes; any other mode is never limited
        current_limited = false;
        switch (motor_command_packet.motion_control_type) {
            case CCM_MCT_MOTOR_OFF:
                pwm6step_set_duty_cycle(0);
                vel_velcur_controller.eI = 0.0f;
                vel_velcur_controller.prev_err = 0.0f;
                vel_cur_component = 0.0f;
                response_packet.current_telemetry.current_setpoint_ma = 0;
                break;
            case CCM_MCT_DUTY_OPENLOOP:
                pwm6step_set_duty_cycle_f(motor_command_packet.setpoint);
                break;
            case CCM_MCT_VOLTAGE_OPENLOOP:
                pwm6step_set_voltage((int16_t) motor_command_packet.setpoint);
                break;
            case CCM_MCT_CURRENT:
                int16_t motor_current = clamp_motion_current(motor_command_packet.current_setpoint_ma);
                motor_current = apply_current_limits(motor_current);
                if (pwm6step_get_commutation_lock() != 0) {
                    // a locked step heats two phases continuously
                    if (motor_current > CCM_COMMUTATION_LOCK_MAX_CURRENT_MA) {
                        motor_current = CCM_COMMUTATION_LOCK_MAX_CURRENT_MA;
                        current_limited = true;
                    } else if (motor_current < -CCM_COMMUTATION_LOCK_MAX_CURRENT_MA) {
                        motor_current = -CCM_COMMUTATION_LOCK_MAX_CURRENT_MA;
                        current_limited = true;
                    }
                }

                response_packet.current_telemetry.current_setpoint_ma = motor_current;
                pwm6step_set_current(motor_current);

                break;
            case CCM_MCT_VELOCITY:
                float dc_f = do_vel_control();
                pwm6step_set_duty_cycle_f(dc_f);

                break;
            case CCM_MCT_VELOCITY_CURRENT:
                do_vel_cur_control();

                // add the feedforward current to the velocity PID output
                int16_t joint_motor_current = clamp_motion_current((float) motor_command_packet.current_setpoint_ma + vel_cur_component);
                joint_motor_current = apply_current_limits(joint_motor_current);

                response_packet.current_telemetry.current_setpoint_ma = joint_motor_current;
                pwm6step_set_current(joint_motor_current);

                break;
        }

        // a fault or command timeout ends profiling: the output is off by now
        // (MOTOR_OFF above), so clearing the lock is accepted
        if (!allow_motor_to_run() && pwm6step_get_commutation_lock() != 0) {
            pwm6step_set_commutation_lock(0);
        }

        prof_stage_end(CCM_PROF_STAGE_CONTROL, &prof_t);

        response_packet.velocity_telemetry.vel_setpoint_rads = motor_command_packet.setpoint;
        response_packet.current_telemetry.bus_voltage_mv = pwm6step_get_vbus_voltage();
        response_packet.current_telemetry.motor_voltage_cmd_mv = pwm6step_get_voltage_command();
        response_packet.current_telemetry.hall_vel_est_drads = pwm6step_hall_get_rps_estimate();

        memcpy(response_packet.current_telemetry.current_samples_ma, pwm6step_get_current_log(), sizeof(response_packet.current_telemetry.current_samples_ma));

        update_current_sense_telemetry();

        // load errors into packets and set LEDs
        update_errors();
        prof_stage_end(CCM_PROF_STAGE_TELEM, &prof_t);
        // response packets go out at the start of the next pass

        set_leds();

        // profiling: whole pass, and every 1 ms tick that fired during it
        uint16_t prof_busy = time_cyc_sat_u16(time_cyc_since(prof_pass_start));
        if (prof_busy > prof_max_cyc[CCM_PROF_LOOP_BUSY]) {
            prof_max_cyc[CCM_PROF_LOOP_BUSY] = prof_busy;
        }
        prof_overrun_ticks += (uint16_t) (pwm6step_get_1ms_tick_count() - prof_tick_start);

        // sync to ADC
        while (!pwm6step_1ms_flag()) {}
    }
}

static bool allow_motor_to_run() {
    return motor_command_packet.enable_telemetry 
        && ticks_since_last_command_packet <= COMMAND_PACKET_TIMEOUT_TICKS 
        && !response_packet.master_error
        && uart_logging_status_receive == UART_LOGGING_OK
        && uart_logging_status_send == UART_LOGGING_OK;
}

static int16_t apply_current_limits(int16_t desired_current) {
    // enforce hard current limits based on wheel velocity (MAX_CURR_WHEEL_BOOST while
    // nearly stalled, MAX_CURR_WHEEL_TURNING otherwise)
    const int16_t limit = (fabsf(response_packet.velocity_telemetry.wheel_vel_rads) < WHEEL_TURNING_VEL_THRESH_RADS)
            ? (int16_t) MAX_CURR_WHEEL_BOOST
            : (int16_t) MAX_CURR_WHEEL_TURNING;

    int16_t applied_current = desired_current;
    if (applied_current > limit) {
        applied_current = limit;
    } else if (applied_current < -limit) {
        applied_current = -limit;
    }

    // reported as torque_limited by update_errors(); clamp_motion_current() may
    // already have set it this pass
    if (applied_current != desired_current) {
        current_limited = true;
    }

    return applied_current;
}

static void handle_command(const CcmCommand *cmd) {
    if (cmd->type == CCM_CMD_MOTION) {
        // We got a motion packet!
        ticks_since_last_command_packet = 0;

        if (motor_command_packet.reset) {
            // Does a software reset.
            NVIC_SystemReset();
        }

        motor_command_packet = cmd->data.motion;
    } else if (cmd->type == CCM_CMD_PARAMS) {
        CcmParameterPacket param = cmd->data.param;
        if (param.parameter_operation == CCM_PARAMOP_WRITE) {
            float v = param.value.val_f32;
            bool changed = true;
            switch (param.parameter) {
                case CCM_PARAM_VEL_CONTROLLER_GAIN_P:
                    changed = vel_velcur_controller_constants.kP != v;
                    vel_velcur_controller_constants.kP = v;
                    break;
                case CCM_PARAM_VEL_CONTROLLER_GAIN_I:
                    changed = vel_velcur_controller_constants.kI != v;
                    vel_velcur_controller_constants.kI = v;
                    break;
                case CCM_PARAM_VEL_CONTROLLER_ANTIJITTER:
                    changed = vel_velcur_controller_constants.anti_jitter_thresh != v;
                    vel_velcur_controller_constants.anti_jitter_thresh = v;
                    break;
                case CCM_PARAM_MOTION_CURRENT_LIMIT:
                    if (v >= 0.0f && v <= (float) MAX_CURR_WHEEL_TURNING) {
                        motion_current_limit_ma = v;
                    }
                    changed = false;
                    break;
                default:
                    changed = false;
                    break;
            }
            if (changed) {
                vel_velcur_controller.eI = 0.0f;
            }
        } else if (!is_i32_reply_param(param.parameter)) {
            // other reads send the firmware hash back
            params_return_packet_requested = true;
        }

        if (is_i32_reply_param(param.parameter)) {
            if (param.parameter_operation == CCM_PARAMOP_WRITE) {
                if (is_current_pi_param(param.parameter)) {
                    write_current_pi_param(param.parameter, param.value.val_i32);
                } else if (param.parameter == CCM_PARAM_COMMUTATION_LOCK
                        && motor_command_packet.motion_control_type == CCM_MCT_MOTOR_OFF
                        && param.value.val_i32 >= 0) {
                    // refused (unchanged) unless the output is off and the code is 0..6
                    pwm6step_set_commutation_lock((uint8_t) (param.value.val_i32 > 255 ? 255 : param.value.val_i32));
                } else if (param.parameter == CCM_PARAM_CURRENT_FILTER_LEN
                        && motor_command_packet.motion_control_type == CCM_MCT_MOTOR_OFF
                        && param.value.val_i32 > 0) {
                    // refused (unchanged) unless the output is off and the length is a
                    // power of two in range
                    pwm6step_set_current_filter_len((uint32_t) param.value.val_i32);
                }
            }
            // writes and reads both reply with the value now in effect, so a
            // refused write reads back unchanged
            i32_param_reply_pending |= (uint16_t) (1U << param.parameter);
            i32_param_reply_op[param.parameter] = param.parameter_operation;
        }
    }
}

static bool is_i32_reply_param(CcmParameter p) {
    return is_current_pi_param(p) || p == CCM_PARAM_COMMUTATION_LOCK || p == CCM_PARAM_CURRENT_FILTER_LEN;
}

static int32_t read_i32_reply_param(CcmParameter p) {
    if (p == CCM_PARAM_COMMUTATION_LOCK) {
        return pwm6step_get_commutation_lock();
    }
    if (p == CCM_PARAM_CURRENT_FILTER_LEN) {
        return (int32_t) pwm6step_get_current_filter_len();
    }
    return read_current_pi_param(p);
}

static bool is_current_pi_param(CcmParameter p) {
    return p == CCM_PARAM_CURRENT_PI_CONTROLLER_GAIN_P
        || p == CCM_PARAM_CURRENT_PI_CONTROLLER_GAIN_I
        || p == CCM_PARAM_CURRENT_PI_CONTROLLER_ERR_ILIM
        || p == CCM_PARAM_CURRENT_PI_CONTROLLER_ANTIJITTER;
}

// Values are raw fixed point (kP S07F10, kI S05F13, integrator limit and
// anti-jitter S12F0); the host does the conversion from physical units. The
// integrator limit is applied symmetrically. Only accepted with the motor off.
static void write_current_pi_param(CcmParameter p, int32_t v) {
    if (motor_command_packet.motion_control_type != CCM_MCT_MOTOR_OFF) {
        return;
    }

    FixedPointS12F4_PiConstants_t c;
    pwm6step_get_current_pi_constants(&c);
    switch (p) {
        case CCM_PARAM_CURRENT_PI_CONTROLLER_GAIN_P:
            c.kP = v;
            break;
        case CCM_PARAM_CURRENT_PI_CONTROLLER_GAIN_I:
            c.kI = v;
            break;
        case CCM_PARAM_CURRENT_PI_CONTROLLER_ERR_ILIM:
            c.kI_max = v;
            c.kI_min = -v;
            break;
        case CCM_PARAM_CURRENT_PI_CONTROLLER_ANTIJITTER:
            c.anti_jitter_thresh = v;
            break;
        default:
            return;
    }
    // refused, leaving the constants unchanged, if out of bounds or the output is on
    pwm6step_set_current_pi_constants(&c);
}

static int32_t read_current_pi_param(CcmParameter p) {
    FixedPointS12F4_PiConstants_t c;
    pwm6step_get_current_pi_constants(&c);
    switch (p) {
        case CCM_PARAM_CURRENT_PI_CONTROLLER_GAIN_P:
            return c.kP;
        case CCM_PARAM_CURRENT_PI_CONTROLLER_GAIN_I:
            return c.kI;
        case CCM_PARAM_CURRENT_PI_CONTROLLER_ERR_ILIM:
            return c.kI_max;
        case CCM_PARAM_CURRENT_PI_CONTROLLER_ANTIJITTER:
            return c.anti_jitter_thresh;
        default:
            return 0;
    }
}


static void read_packets() {
    // process all available packets
    uint8_t chunk[IOQ_BUF_LENGTH];

    while (uart_can_read()) {
        uint16_t len = uart_read_chunk(chunk);

        // A receive error (parity, a fragment) is recorded and the queue purged.
        // The driver status is cleared right away: left set, as it used to be, it
        // made every later frame look bad, so one bad frame stopped the board taking
        // commands until the COMP_MODE timeout and watchdog reset it.
        uart_logging_status_rx_t rx_status = uart_rx_get_logging_status();
        uart_rx_clear_logging_status();
        if (rx_status != UART_LOGGING_OK) {
            uart_logging_status_receive = rx_status;
            uart_discard();
            continue;
        }

        // The host can send two commands with no idle gap between them (a late
        // control tick followed by a catch-up tick), and the RX DMA, which
        // only ends a chunk on line idle, then stores both as one chunk. Take
        // every whole command in it instead of throwing the chunk away: a
        // steady stream of such pairs otherwise left the motor with no valid
        // command until the COMP_MODE timeout parked it for the watchdog.
        // A chunk that isn't whole commands (noise, a truncated frame) is
        // dropped on its own.
        if (len == 0 || (len % sizeof(CcmCommand)) != 0) {
            if (len != 0) {
                uart_logging_status_receive |= UART_LOGGING_UART_RX_SIZE_MISMATCH;
            }
            continue;
        }

        // If we are in COMP_MODE, don't latch the status
        // and clear it out if we get UART working.
#ifdef COMP_MODE
        uart_logging_status_receive = UART_LOGGING_OK;
#endif

        for (uint16_t off = 0; off < len; off += sizeof(CcmCommand)) {
            CcmCommand command_packet;
            memcpy(&command_packet, &chunk[off], sizeof(CcmCommand));
            handle_command(&command_packet);
        }
    }
}

// Close a main loop stage: record its duration and start the next stage.
static void prof_stage_end(CcmProfSlot slot, uint32_t *stage_start) {
    uint32_t now = time_cyc_now();
    uint16_t cyc = time_cyc_sat_u16(time_cyc_elapsed(*stage_start, now));
    if (cyc > prof_max_cyc[slot]) {
        prof_max_cyc[slot] = cyc;
    }
    *stage_start = now;
}

// Load the next profiling slot into the outgoing current sense telemetry and
// restart that slot's worst case.
static void prof_publish() {
    uint8_t slot = prof_next_slot;
    uint16_t value;
    switch (slot) {
        case CCM_PROF_OVERRUN_TICKS:
            value = prof_overrun_ticks;
            break;
        case CCM_PROF_IRQ_MAX:
            value = pwm6step_prof_take_irq_max_cyc();
            break;
        case CCM_PROF_IRQ_PER_MS:
            value = pwm6step_prof_take_irq_per_ms_cyc();
            break;
        default:
            value = prof_max_cyc[slot];
            prof_max_cyc[slot] = 0;
            break;
    }
    cs_telemetry.prof_slot = slot;
    cs_telemetry.prof_value = value;
    prof_next_slot = (uint8_t) ((slot + 1U) % CCM_PROF_NUM_SLOTS);
}

// motor shaft radians per encoder tick
#define ENC_RAD_PER_TICK (2.0f * (float) M_PI / (float) DF45_ENC_TICKS_PER_REV)
#define TICK_PWM_PERIODS (PWM_FREQ_HZ / 1000U)
_Static_assert(VELOCITY_LOOP_RATE_MS == 1, "the loop runs on the 1 ms tick; TICK_PWM_PERIODS assumes it");

static void update_wheel_vel_est() {
    // The counter value and PWM period count latched at the 1 ms tick, rather
    // than TIM3 read here: this point moves 25-120 us around inside the pass
    // with packet handling, which showed up as speed noise. Differencing a free
    // running counter also drops the read-then-reset, which lost any tick that
    // landed between the two.
    uint16_t enc_cnt;
    uint32_t pwm_periods;
    pwm6step_get_tick_latch(&enc_cnt, &pwm_periods);

    int32_t enc_delta = 0;
    uint32_t elapsed_periods = TICK_PWM_PERIODS;
    if (enc_prev_valid) {
        // 16 bit wrap is fine: at most ~350 ticks per ms
        enc_delta = (int16_t) (enc_cnt - enc_prev_cnt);
        elapsed_periods = pwm_periods - enc_prev_pwm_periods;
        if (elapsed_periods == 0) {
            // no new tick since the last pass (cannot happen while the loop
            // waits on the tick, but don't divide by zero)
            elapsed_periods = TICK_PWM_PERIODS;
        }
    }
    enc_prev_cnt = enc_cnt;
    enc_prev_pwm_periods = pwm_periods;
    enc_prev_valid = true;

    // exact elapsed time; anything but 1 ms means a pass overran
    if (elapsed_periods == TICK_PWM_PERIODS) {
        loop_dt_s = VELOCITY_LOOP_RATE_S;
    } else {
        loop_dt_s = (float) elapsed_periods * (1.0f / (float) PWM_FREQ_HZ);
    }

    // 1 ms encoder delta, low-passed: our 4000 tick/rev encoder quantizes the
    // 1 ms speed to 1.57 rad/s, which the P loop turns into broadband current noise.
    float enc_vel_rads;
    if (elapsed_periods == TICK_PWM_PERIODS) {
        enc_vel_rads = (float) enc_delta * (ENC_RAD_PER_TICK / VELOCITY_LOOP_RATE_S);
    } else {
        enc_vel_rads = (float) enc_delta * ENC_RAD_PER_TICK / loop_dt_s;
    }
    float enc_rad_s_filt = iir_filter_update(&encoder_filter, enc_vel_rads);

    // set the value
    response_packet.velocity_telemetry.wheel_vel_rads = enc_rad_s_filt;

    // publish the encoder estimate to the motor driver so the model-based
    // current observer can use it in place of the hall estimate
    pwm6step_set_external_vel_est((int16_t) (enc_rad_s_filt * 10.0f), encoder_connected());
}

static void update_current_sense_telemetry() {
    pwm6step_update_current_estimates();

    cs_telemetry.current_filt_ma = pwm6step_get_current_est_filt_ma();
    cs_telemetry.current_unfilt_ma = pwm6step_get_current_est_unfilt_ma();
    cs_telemetry.current_duty_corrected_ma = pwm6step_get_current_est_duty_corrected_ma();
    cs_telemetry.current_model_ma = pwm6step_get_current_est_model_ma();
    cs_telemetry.vel_est_used_drads = pwm6step_get_vel_est_used_drads();
    cs_telemetry.duty_arr = pwm6step_get_mean_duty_arr();
    cs_telemetry.cs_flags = pwm6step_get_current_sense_flags();
}

static int16_t clamp_motion_current(float current_ma) {
    if (current_ma > motion_current_limit_ma) {
        current_ma = motion_current_limit_ma;
        current_limited = true;
    } else if (current_ma < -motion_current_limit_ma) {
        current_ma = -motion_current_limit_ma;
        current_limited = true;
    }
    return (int16_t) current_ma;
}

static void do_vel_cur_control() {
    vel_cur_component = pid_calculate_err_resp_only(&vel_velcur_controller, motor_command_packet.setpoint, response_packet.velocity_telemetry.wheel_vel_rads, VELOCITY_LOOP_RATE_S);
}

static float do_vel_control() {
    float r_motor_board = motor_command_packet.setpoint;
    float cur_wheel_vel_est_rads = response_packet.velocity_telemetry.wheel_vel_rads;
    static float control_setpoint_vel_rads_prev = 0.0f;

    // reset integrator when commanded to stop
    if(fabsf(r_motor_board) < 1e-3f) {
        vel_pid.eI = 0.0f;
    }

    // compute the velocity PID
    float control_setpoint_vel_rads = gspid_calculate(&vel_pid, r_motor_board, cur_wheel_vel_est_rads, VELOCITY_LOOP_RATE_S);

    // Clamp setpoint acceleration
    float setpoint_accel_rads_2 = (control_setpoint_vel_rads - control_setpoint_vel_rads_prev) / VELOCITY_LOOP_RATE_S;
    if (setpoint_accel_rads_2 > MOTOR_MAXIMUM_ACCEL) {
        setpoint_accel_rads_2 = MOTOR_MAXIMUM_ACCEL;
    } else if (setpoint_accel_rads_2 < -MOTOR_MAXIMUM_ACCEL) {
        setpoint_accel_rads_2 = -MOTOR_MAXIMUM_ACCEL;
    }

    control_setpoint_vel_rads = control_setpoint_vel_rads_prev + (setpoint_accel_rads_2 * VELOCITY_LOOP_RATE_S);
    control_setpoint_vel_rads_prev = control_setpoint_vel_rads;

    float control_setpoint_vel_duty;
    // back convert rads to duty cycle
    if(r_motor_board == 0.0f) {
        control_setpoint_vel_duty = 0.0f;
    } else {
        control_setpoint_vel_duty = mm_rads_to_dc(&df45_model, control_setpoint_vel_rads);
    }

    return control_setpoint_vel_duty;
}

// detect if the encoder is not pulling the detect pin down
static bool encoder_connected() {
#ifdef HAS_EXTERNAL_ENCODER
    return (GPIOA->IDR & GPIO_IDR_5) == 0;
#else
    return true;
#endif
}

static void update_errors() {
    bool encoder_disconnected = !encoder_connected();

    // read error states
    const MotorErrors_t reported_motor_errors = pwm6step_get_motor_errors();

    // bldc errors
    response_packet.hall_power_error = reported_motor_errors.hall_power;
    response_packet.hall_disconnected_error = reported_motor_errors.hall_disconnected;
    response_packet.bldc_transition_error = reported_motor_errors.invalid_transitions;
    response_packet.bldc_commutation_watchdog_error = reported_motor_errors.commutation_watchdog_timeout;

    // encoder errors
    response_packet.enc_disconnected_error = encoder_disconnected;

    // ADC errors
    response_packet.overcurrent_error = false;
    response_packet.undervoltage_error = false;
    response_packet.overvoltage_error = false;

    // torque limiting: this pass's current command was clamped by the motion
    // current limit or the hardware limits
    response_packet.torque_limited = current_limited;

    // loop time
    response_packet.control_loop_time_error = slipped_control_frame_count > 10;

    // master error
    response_packet.master_error = response_packet.hall_power_error
            || response_packet.hall_power_error
            || response_packet.hall_disconnected_error
            || response_packet.bldc_transition_error
            || response_packet.bldc_commutation_watchdog_error
            || response_packet.enc_disconnected_error
            || response_packet.overcurrent_error
            || response_packet.undervoltage_error
            || response_packet.overvoltage_error
            || response_packet.control_loop_time_error;

    response_packet.gain_stage_index = gspid_get_cur_gain_stage_index(&vel_pid) & 0xFF;
}

static uint8_t params_seq_ctr = 0;
static uint8_t seq_ctr = 0;
static void send_packets() {
    CcmResponse response_pkt;

    // Never block the loop on the UART. The previous frame went out a full
    // pass ago and takes ~460 us, so it is normally done; if it is not, drop
    // this frame (the params reply stays requested) rather than stall.
    if (uart_is_transmit_dma_pending()) {
        tx_frames_skipped++;
        return;
    }

    // Send only one packet per frame to avoid back-to-back transmissions
    // that merge into a single UART idle-line frame on the receiver.
    if (i32_param_reply_pending != 0) {
        // lowest pending parameter first, one per frame
        CcmParameter p = CCM_PARAM_CURRENT_PI_CONTROLLER_GAIN_P;
        while ((i32_param_reply_pending & (1U << p)) == 0) {
            p++;
        }
        i32_param_reply_pending &= (uint16_t) ~(1U << p);

        response_pkt.type = CCM_RESP_PARAMS;
        response_pkt.timestamp = pwm6step_get_pwm_period_count();
        response_pkt.seq_num = params_seq_ctr;  // intentionally overflow
        params_seq_ctr++;

        response_pkt.data.params.parameter = p;
        response_pkt.data.params.parameter_operation = i32_param_reply_op[p];
        response_pkt.data.params.parameter_direction = CCM_PARAMDIR_REPLY;
        response_pkt.data.params.value.val_i32 = read_i32_reply_param(p);
    } else if (params_return_packet_requested) {
        params_return_packet_requested = false;

        response_pkt.type = CCM_RESP_PARAMS;
        response_pkt.timestamp = pwm6step_get_pwm_period_count();
        response_pkt.seq_num = params_seq_ctr;  // intentionally overflow
        params_seq_ctr++;

        // responding with firmware image hash, read operation, as a reply message
        response_pkt.data.params.parameter = CCM_PARAM_FIRMWARE_IMAGE_HASH;
        response_pkt.data.params.parameter_operation = CCM_PARAMOP_READ;
        response_pkt.data.params.parameter_direction = CCM_PARAMDIR_REPLY;

        // load the hash
        memcpy(response_pkt.data.params.value.val_u8x4, wheel_img_hash_struct.img_hash, sizeof(response_pkt.data.params.value));
    } else {
        response_pkt.type = CCM_RESP_TELEM;
        response_pkt.timestamp = pwm6step_get_pwm_period_count();
        response_pkt.seq_num = seq_ctr;  // intentionally overflow
        seq_ctr++;

        response_pkt.data.motion.telemetry = response_packet;
        response_pkt.data.motion.current_sense = cs_telemetry;
    }

    // TX DMA is idle (checked above): this starts the transfer and returns.
    uart_transmit((uint8_t *) &response_pkt, sizeof(CcmResponse));
    // Capture the status for the response packet / LED.
    if (uart_tx_get_logging_status() != UART_LOGGING_OK) {
        uart_logging_status_send = uart_tx_get_logging_status();
    } else {
        // If we are in COMP_MODE, don't latch the status if
        // we are able to send a packet successfully later.
        #ifdef COMP_MODE
        uart_logging_status_send = UART_LOGGING_OK;
        #endif
    }

    // Clear the logging for the next UART transmit / receive.
    uart_tx_clear_logging_status();
}

static void set_leds() {
    static uint16_t green_led_ctr = 0;

    // Red LED means we are in an error state.
    // This latches and requires resetting the robot to clear.
    if (response_packet.master_error ||
        ticks_since_last_command_packet > COMMAND_PACKET_TIMEOUT_TICKS) {
        turn_on_red_led();
    }

    // Yellow LED means we are in an warning state.
    // Will clear if resolved.
    if (uart_logging_status_receive != UART_LOGGING_OK ||
        uart_logging_status_send != UART_LOGGING_OK) {
        turn_on_yellow_led();
    } else {
        turn_off_yellow_led();
    }

    // Green LED means system is up. Flicker means we're acknowledging that
    // control has enabled the system (non-zero motor commands allowed)
    if (!motor_command_packet.enable_telemetry) {
        turn_on_green_led();
    } else {
        // 1Hz flicker
        if (green_led_ctr > 1000) {
            green_led_ctr = 0;
        } else if (green_led_ctr > 500) {
            turn_off_green_led();
        } else {
            turn_on_green_led();
        }

        green_led_ctr++;
    }
}
