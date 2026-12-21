#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <stm32f031x6.h>

#include "ateam-common-packets/include/stspin_current.h"

#include "6step_current.h"
#include "current_sensing.h"
#include "pid.h"
#include "system.h"
#include "time.h"

typedef enum MotorDirection {
    CLOCKWISE,
    COUNTER_CLOCKWISE
} MotorDirection_t;

//////////////////////
//  motor commands  //
//////////////////////

typedef enum _MotorControlMode {
    DUTY = 0,
    VOLTAGE  = 1,
    CURRENT = 2,
} MotorControlMode;

static volatile MotorControlMode motor_control_mode = DUTY;
static volatile MotorDirection_t commanded_motor_direction = CLOCKWISE;

static volatile uint16_t current_duty_cycle = 0;
static volatile uint8_t hall_recorded_state_on_transition = 0;
static volatile bool motor_output_enabled = false;

/////////////////////
//  hall velocity  //
/////////////////////

static bool hall_speed_estimate_valid = false;
static volatile uint32_t hall_last_transition_ticks = 0;
static volatile MotorDirection_t hall_detected_direction = CLOCKWISE;
static uint8_t current_hall_value = 0;
static uint8_t prev_hall_value = 0;

//////////////////////
//  error handling  //
//////////////////////

static MotorErrors_t motor_errors;

static int hall_power_error_count = 0;
static int hall_disconnect_error_count = 0;
static int hall_transition_error_count = 0;

///////////////////
//  Current PID  //
///////////////////

const Uint16FixedPoint_t S0F16_4096_OVER_9000 = 29826;

static FixedPointS12F4_PiController_t current_controller;
// owned here rather than pointing at the caller's constants, so the gains can
// be updated at runtime (pwm6step_set_current_pi_constants)
static FixedPointS12F4_PiConstants_t current_pi_constants;

// Commutation lock (CCM_PARAM_COMMUTATION_LOCK), profiling only: 0 off, or the
// hall code 1..6 whose commutation step is driven regardless of the halls.
static volatile uint8_t commutation_lock_hall = 0;

static volatile uint16_t measured_current = 0;
static volatile uint16_t measured_vbus_voltage = 0;
static volatile uint16_t last_voltage_command_mv = 0;
static volatile int32_t dvdt_limited_voltage_command_mv = 0;

//////////////////////////////////
//  current sense instrumentation //
//////////////////////////////////

// See CURRENT_SENSING_INVESTIGATION.md. Three estimates of phase current are
// produced concurrently from the same 1ms frame so they can be compared at the
// control board.

// externally supplied velocity estimate (quadrature encoder), deci-rad/s
static volatile int16_t external_vel_est_drads = 0;
static volatile bool external_vel_est_valid = false;
static volatile bool use_external_vel_est = false;

// estimator outputs, republished once per 1ms telemetry frame
static volatile uint16_t cs_est_filt_ma = 0;
static volatile uint16_t cs_est_unfilt_ma = 0;
static volatile uint16_t cs_est_duty_corrected_ma = 0;
static volatile int16_t cs_est_model_ma = 0;
static volatile int16_t cs_vel_est_used_drads = 0;
static volatile uint16_t cs_mean_duty_arr = 0;
static volatile uint8_t cs_flags = 0;

// Frame accumulator for the tap the control loop does not run on. The control
// path tap is already averaged by current_filter[], but both taps have to be
// averaged over the same window for the comparison to mean anything.
static uint32_t cs_alt_tap_accu = 0;
static uint16_t cs_alt_tap_samples = 0;

// duty accumulator over the frame. The current estimate is an average over the
// frame, so the duty it gets divided by has to be an average over the same
// window rather than whatever duty happens to be commanded at frame close.
static uint32_t cs_duty_arr_accu = 0;
static uint16_t cs_duty_arr_samples = 0;

////////////////////////////////
//  local data and functions  //
////////////////////////////////

#define CH1_FULL (TIM_CCER_CC1E | TIM_CCER_CC1NE)
#define CH2_FULL (TIM_CCER_CC2E | TIM_CCER_CC2NE)
#define CH3_FULL (TIM_CCER_CC3E | TIM_CCER_CC3NE)

#define CH1_AND_CH2 (CH1_FULL | CH2_FULL)
#define CH2_AND_CH3 (CH2_FULL | CH3_FULL)
#define CH1_AND_CH3 (CH1_FULL | CH3_FULL)

#define COAST_CHANNEL_EN_MAP  (0)
#define COAST_CHANNEL_DIS_MAP (CH1_FULL | CH2_FULL | CH3_FULL)
#define BREAK_CHANNEL_EN_MAP  (TIM_CCER_CC1NE | TIM_CCER_CC2NE | TIM_CCER_CC3NE)
#define BREAK_CHANNEL_DIS_MAP (TIM_CCER_CC1E  | TIM_CCER_CC2E  | TIM_CCER_CC3E )

#define COAST_COMMUTATION {false, false, false, false, false, false}

#ifdef BRAKE_HIGH_SIDE
    #define BRAKE_COMMUTATION {false, true,  false, true,  false, true }
#else
    #define BRAKE_COMMUTATION {true,  false, true,  false, true,  false}
#endif

#ifdef BRAKE_ON_HALL_ERROR
    #define HALL_ERROR_COMMUTATION BRAKE_COMMUTATION 
#else
    #define HALL_ERROR_COMMUTATION COAST_COMMUTATION
#endif

static const int ESTOP_COMMUTATION_INDEX = 0;
static const int BRAKE_COMMUTATION_INDEX = 8;
static const int COAST_COMMUTATION_INDEX = 9;

/**
 * @brief clockwise transition table
 * 
 * Hall sensors should produce a gray-coded 3-bit value, meaning
 * 0 (0'b000) and 7 (0'b111) are invalid. The signal wires have
 * pull up resistors so 7 probably means one or more wires is unplugged,
 * and 0 probably means there's a power issue.
 * 
 * Clockwise (human readable order)
 * D  H3 H2 H1 -> P1 P2 P3 -> W1L W1H W2L W2H W3L W3H 
 * 1  0  0  1     V  H  G      0   1   0   0   1   0
 * 3  0  1  1     H  V  G      0   0   0   1   1   0
 * 2  0  1  0     G  V  H      1   0   0   1   0   0
 * 6  1  1  0     G  H  V      1   0   0   0   0   1
 * 4  1  0  0     H  G  V      0   0   1   0   0   1
 * 5  1  0  1     V  G  H      0   1   1   0   0   0
 * 
 * Clockwise (direct hall index order)
 * 1  0  0  1     V  H  G      0   1   0   0   1   0
 * 2  0  1  0     G  V  H      1   0   0   1   0   0
 * 3  0  1  1     H  V  G      0   0   0   1   1   0
 * 4  1  0  0     H  G  V      0   0   1   0   0   1
 * 5  1  0  1     V  G  H      0   1   1   0   0   0
 * 6  1  1  0     G  H  V      1   0   0   0   0   1
 * 
 */
static bool cw_commutation_table[10][6] = {
    HALL_ERROR_COMMUTATION,    
    {false, true,  false, false, true,  false},
    {true,  false, false, true,  false, false},
    {false, false, false, true,  true,  false},
    {false, false, true,  false, false, true },
    {false, true,  true,  false, false, false},
    {true,  false, false, false, false, true },
    HALL_ERROR_COMMUTATION,
    BRAKE_COMMUTATION,
    COAST_COMMUTATION
};

// Hall sequence the clockwise commutation table drives (1 -> 3 -> 2 -> 6 -> 4 -> 5,
// the order of the table above), used to decode the rotor direction.
static uint8_t cw_expected_hall_transition_table[8] = {
    0x0, // 0 -> 0, error state
    0x3, // 1 -> 3
    0x6, // 2 -> 6
    0x2, // 3 -> 2
    0x5, // 4 -> 5
    0x1, // 5 -> 1
    0x4, // 6 -> 4
    0x7, // 7 -> 7, error state
};

/**
 * @brief counter clockwise transition table
 * 
 * Hall sensors should produce a gray-coded 3-bit value, meaning
 * 0 (0'b000) and 7 (0'b111) are invalid. The signal wires have
 * pull up resistors so 7 probably means one or more wires is unplugged,
 * and 0 probably means there's a power issue.
 * 
 * Counter Clockwise (human readable order)
 * D  H3 H2 H1 -> P1 P2 P3 -> W1L W1H W2L W2H W3L W3H
 * 1   0  0  1    V  H  G      1   0   0   0   0   1
 * 5   1  0  1    V  G  H      1   0   0   1   0   0
 * 4   1  0  0    H  G  V      0   0   0   1   1   0
 * 6   1  1  0    G  H  V      0   1   0   0   1   0
 * 2   0  1  0    G  V  H      0   1   1   0   0   0
 * 3   0  1  1    H  V  G      0   0   1   0   0   1
 * 
 * Counter Clockwise (direct hall index order)
 * 1   0  0  1    V  H  G      1   0   0   0   0   1
 * 2   0  1  0    G  V  H      0   1   1   0   0   0
 * 3   0  1  1    H  V  G      0   0   1   0   0   1
 * 4   1  0  0    H  G  V      0   0   0   1   1   0
 * 5   1  0  1    V  G  H      1   0   0   1   0   0
 * 6   1  1  0    G  H  V      0   1   0   0   1   0
 *
 */

static bool ccw_commutation_table[10][6] = {
    HALL_ERROR_COMMUTATION,
    {true,  false, false, false, false, true },
    {false, true,  true,  false, false, false},
    {false, false, true,  false, false, true},
    {false, false, false, true,  true,  false},
    {true,  false, false, true,  false, false},
    {false, true,  false, false, true,  false},
    HALL_ERROR_COMMUTATION,
    BRAKE_COMMUTATION,
    COAST_COMMUTATION
};

// Hall sequence the counter-clockwise commutation table drives
// (1 -> 5 -> 4 -> 6 -> 2 -> 3, the order of the table above).
static uint8_t ccw_expected_hall_transition_table[8] = {
    0x0, // 0 -> 0, error state
    0x5, // 1 -> 5
    0x3, // 2 -> 3
    0x1, // 3 -> 1
    0x6, // 4 -> 6
    0x4, // 5 -> 4
    0x2, // 6 -> 2
    0x7, // 7 -> 7, error state
};

//////////////////////////////////////////////
//  internal function forward declarations  //
//////////////////////////////////////////////

static void pwm6step_setup_hall_timer();
static void pwm6step_setup_commutation_timer();
static void TIM2_IRQHandler_HallTransition();
static void perform_commutation_cycle();
static uint8_t read_hall();
static void set_commutation_estop();
static void set_commutation_for_hall(uint8_t hall_value, bool estop);
static void trigger_commutation();

static void set_duty_cycle(uint16_t duty_cycle);
static void apply_voltage(uint16_t voltage_mv);
static void set_voltage(uint16_t voltage_mv);
static void set_current(uint16_t current_ma);



/**
 * @brief sets up the hall sensor timer
 * 
 * The hall sensor timer is TIM2. The hall timer can be used to
 * trigger a TIM1 COM event which will call back it's interrupt handler
 */
static void pwm6step_setup_hall_timer() {
    //////////////////////////
    //  IO setup            //
    //   - PA0 <- HALL1/A+  //
    //   - PA1 <- HALL2/B+  //
    //   - PA2 <- HALL3/C+  //
    //////////////////////////

    // config as alternate function
    GPIOA->MODER |= (GPIO_MODER_MODER0_1 | GPIO_MODER_MODER1_1 | GPIO_MODER_MODER2_1);

    // set alternate function to TIM2
    GPIOA->AFR[0] |= (0x2 << GPIO_AFRL_AFSEL0_Pos);
    GPIOA->AFR[0] |= (0x2 << GPIO_AFRL_AFSEL1_Pos);
    GPIOA->AFR[0] |= (0x2 << GPIO_AFRL_AFSEL2_Pos);

    ///////////////////////
    //  TIM2 core setup  //
    ///////////////////////

	TIM2->CR1 = 0;
	// XOR TI1 to TI3, reset signal used as TRGO
	TIM2->CR2 = TIM_CR2_TI1S;
	// TI1 (filtered) edge detector as TRGI, slave mode: reset
	TIM2->SMCR = TIM_SMCR_TS_2 | TIM_SMCR_SMS_2;
	TIM2->SR = 0;
	TIM2->DIER = 0;
	// IC1 is mapped to TI1 filtered (XOR output)
	TIM2->CCMR1 = TIM_CCMR1_CC1S | (7 << TIM_CCMR1_IC1F_Pos);
	TIM2->CCMR2 = 0;
	// CCR1 in input mode, capture all edges of TI1F
	TIM2->CCER = TIM_CCER_CC1E;
	TIM2->CNT = 0;
	TIM2->PSC = 0; // => 48MHz
	TIM2->ARR = UINT32_MAX;
	TIM2->EGR = TIM_EGR_UG;

    NVIC_SetPriority(TIM2_IRQn, 0);
    NVIC_EnableIRQ(TIM2_IRQn);

    TIM2->CR1 |= TIM_CR1_CEN;
}

#define CCMR1_PHASE1_OFF (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2)
#define  CCER_PHASE1_OFF (TIM_CCER_CC1E)
#define CCMR1_PHASE1_LOW (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_0 | TIM_CCMR1_OC1M_2)
#define  CCER_PHASE1_LOW (TIM_CCER_CC1NE)
#define CCMR1_PHASE1_HIGH (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_0 | TIM_CCMR1_OC1M_2)
#define  CCER_PHASE1_HIGH (TIM_CCER_CC1E)
#define CCMR1_PHASE1_PWM (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_0 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1CE)
// #define CCMR1_PHASE1_PWM (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1CE)
#define  CCER_PHASE1_PWM (TIM_CCER_CC1E | TIM_CCER_CC1NE)
#define CCMR1_PHASE1_PWM_BRAKE (TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1CE)
#define  CCER_PHASE1_PWM_BRAKE (TIM_CCER_CC1NE)

#define CCMR1_PHASE2_OFF (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_2)
#define  CCER_PHASE2_OFF (TIM_CCER_CC2E)
#define CCMR1_PHASE2_LOW (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_0 | TIM_CCMR1_OC2M_2)
#define  CCER_PHASE2_LOW (TIM_CCER_CC2NE)
#define CCMR1_PHASE2_HIGH (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_0 | TIM_CCMR1_OC2M_2)
#define  CCER_PHASE2_HIGH (TIM_CCER_CC2E)
#define CCMR1_PHASE2_PWM (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_0 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2CE)
// #define CCMR1_PHASE2_PWM (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2CE)
#define  CCER_PHASE2_PWM (TIM_CCER_CC2E | TIM_CCER_CC2NE)
#define CCMR1_PHASE2_PWM_BRAKE (TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2CE)
#define  CCER_PHASE2_PWM_BRAKE (TIM_CCER_CC2NE)

#define CCMR2_PHASE3_OFF (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_2)
#define  CCER_PHASE3_OFF (TIM_CCER_CC3E)
#define CCMR2_PHASE3_LOW (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_0 | TIM_CCMR2_OC3M_2)
#define  CCER_PHASE3_LOW (TIM_CCER_CC3NE)
#define CCMR2_PHASE3_HIGH (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_0 | TIM_CCMR2_OC3M_2)
#define  CCER_PHASE3_HIGH (TIM_CCER_CC3E)
#define CCMR2_PHASE3_PWM (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_0 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3CE)
// #define CCMR2_PHASE3_PWM (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3CE)
#define  CCER_PHASE3_PWM (TIM_CCER_CC3E | TIM_CCER_CC3NE)
#define CCMR2_PHASE3_PWM_BRAKE (TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3CE)
#define  CCER_PHASE3_PWM_BRAKE (TIM_CCER_CC3NE)

// #define CCMR2_TIM4_ADC_TRIG (TIM_CCMR2_OC4PE | TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4CE);
#ifdef CS_SYNC_SAMPLING
// CCR4 is rewritten every time duty changes, and duty is written from the ADC
// callback mid-period. Without preload that write can land between the compare
// match and the end of the period, producing a spurious or missing trigger.
// CCR1/2/3 already preload via OCxPE; CH4 has to opt in the same way.
#define CCMR2_TIM4_ADC_TRIG (TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4PE);
#else
#define CCMR2_TIM4_ADC_TRIG (TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4M_1);
#endif
#define CCER_TIM4_ADC_TRIG (TIM_CCER_CC4E)

/**
 * @brief 
 * 
 * @param pwm_freq_hz 
 */
static void pwm6step_setup_commutation_timer() {
    ////////////////////////////
    //  TIM1 Setup IO         //
    //      - PA8  TIM1_CH1   //
    //      - PA9  TIM1_CH2   //
    //      - PA10 TIM1_CH3   //
    //      - PB13 TIM1_CH1N  //
    //      - PB14 TIM1_CH2N  //
    //      - PB15 TIM1-CH3N  //
    ////////////////////////////

    // set OC_SEL = 0, OC signal visible only to MCU, no action on gate driver
    GPIOA->MODER |= (GPIO_MODER_MODER11_0); // output (def push pull)
    GPIOA->PUPDR |= (GPIO_PUPDR_PUPDR11_1); // pull down
    GPIOA->BSRR |= GPIO_BSRR_BR_11; // clear bit

    // set OC 100mA, leave standby
    GPIOF->MODER |= (GPIO_MODER_MODER6_0 | GPIO_MODER_MODER7_0);
    GPIOF->PUPDR |= (GPIO_PUPDR_PUPDR6_1 | GPIO_PUPDR_PUPDR7_1);
    GPIOF->BSRR |= (GPIO_BSRR_BS_6 | GPIO_BSRR_BR_7);

    // set pin direction to AF
    GPIOA->MODER |= (GPIO_MODER_MODER8_1 | GPIO_MODER_MODER9_1 | GPIO_MODER_MODER10_1);
    GPIOB->MODER |= (GPIO_MODER_MODER13_1 | GPIO_MODER_MODER14_1 | GPIO_MODER_MODER15_1);

    GPIOA->PUPDR |= (GPIO_PUPDR_PUPDR8_1 | GPIO_PUPDR_PUPDR9_1 | GPIO_PUPDR_PUPDR10_1);
    GPIOB->PUPDR |= (GPIO_PUPDR_PUPDR13_1 | GPIO_PUPDR_PUPDR14_1 | GPIO_PUPDR_PUPDR15_1);

    // set pin alterate function numbers to 0x2 (AF for TIM1)
    GPIOA->AFR[1] |= (0x2 << GPIO_AFRH_AFSEL8_Pos); // PA8
    GPIOA->AFR[1] |= (0x2 << GPIO_AFRH_AFSEL9_Pos); // PA9
    GPIOA->AFR[1] |= (0x2 << GPIO_AFRH_AFSEL10_Pos); // PA10
    GPIOB->AFR[1] |= (0x2 << GPIO_AFRH_AFSEL13_Pos); // PB13
    GPIOB->AFR[1] |= (0x2 << GPIO_AFRH_AFSEL14_Pos); // PB14
    GPIOB->AFR[1] |= (0x2 << GPIO_AFRH_AFSEL15_Pos); // PB15

    ///////////////////////
    //  TIM1 Base Setup  //
    ///////////////////////

    // set the prescaler
    TIM1->PSC = PWM_TIM_PRESCALER;

    // set PWM period relative to the scaled sysclk. Center-aligned: the counter
    // runs 0 -> ARR -> 0, so the period is 2 * ARR timer clocks (not
    // 2 * (ARR + 1) as in edge-aligned mode).
    TIM1->ARR = ARR_REG_VALUE;

#ifdef CS_SYNC_SAMPLING
    // CMS = 0b10 flags capture/compare on up-count only. In CMS = 0b11 the CC4
    // event fires on both ramps, and at low duty the two triggers land close
    // enough together that the second arrives with the ADC still busy, while the
    // down-ramp trigger's sample aperture overruns the trailing switching edge.
    // Counting and the OCxREF waveforms are identical across CMS 01/10/11, so
    // the PWM output is unaffected. Side effect: TIM1_CC_IRQHandler rate halves.
    TIM1->CR1 = (TIM_CR1_ARPE | TIM_CR1_CMS_1);
#else
    TIM1->CR1 = (TIM_CR1_ARPE | TIM_CR1_CMS);
#endif
    TIM1->CR2 = (TIM_CR2_CCPC);
	TIM1->SMCR = TIM_SMCR_OCCS | TIM_SMCR_ETF | TIM_SMCR_TS_0;

    // set channel 4 PWM mode 1, affects OC4REF as input to ADC
    // should be co triggered with ch1-3 commutation
    TIM1->CCMR1 = CCMR1_PHASE1_OFF | CCMR1_PHASE2_OFF;
    TIM1->CCMR2 = CCMR2_PHASE3_OFF | CCMR2_TIM4_ADC_TRIG;
    // enable the channel
    TIM1->CCER |= CCER_PHASE1_OFF | CCER_PHASE2_OFF | CCER_PHASE3_OFF | CCER_TIM4_ADC_TRIG;
    // set adc trigger offset
#ifdef CS_SYNC_SAMPLING
    // duty starts at zero, so there is no on-window to sample yet. Park the
    // trigger at the last value that can still match; set_duty_cycle() moves it
    // as soon as the motor is commanded.
    TIM1->CCR4 = ARR_REG_VALUE - 1;
#else
    TIM1->CCR4 = 22;
#endif

    // generate an update event to reload the PSC
    TIM1->EGR |= (TIM_EGR_UG | TIM_EGR_COMG);

    TIM1->BDTR |= TIM_BDTR_MOE;
    TIM1->CR1 |= TIM_CR1_CEN;

    perform_commutation_cycle();
    trigger_commutation();
}

void TIM2_IRQHandler()
{
    uint32_t sr = TIM2->SR;
    TIM2->SR = ~(TIM_SR_UIF | TIM_SR_CC1IF);  // rc_w0: writing 0 clears, writing 1 no-ops

    // CC1IF set only on real IC1 capture (hall edge). UIF also fires on software UG
    // and counter overflow — don't update speed estimate for those.
    if (sr & TIM_SR_CC1IF) {
        hall_last_transition_ticks = TIM2->CCR1;
        hall_speed_estimate_valid = true;
    }

    perform_commutation_cycle();
}

// Both filters hold quantities that fit a u16 (bus mV, and current clamped to
// 9000 mA), and RAM on this part is scarce. Accumulate into a u32 local.
static uint16_t voltage_filter[4];
static size_t voltage_filter_index = 0;

// Moving average of the control tap. Its length is live
// (CCM_PARAM_CURRENT_FILTER_LEN): any power of two up to the buffer size, held
// as a mask and a shift so the interrupt never divides (no hardware divide on
// the M0). Changed only with the output off, by
// pwm6step_set_current_filter_len().
static uint16_t current_filter[CCM_CURRENT_FILTER_LEN_MAX];
static size_t current_filter_ind = 0;
static uint32_t current_filter_sum = 0;
static uint32_t current_filter_mask = CCM_CURRENT_FILTER_LEN_DEFAULT - 1;
static uint32_t current_filter_shift = 5;
_Static_assert((1U << 5) == CCM_CURRENT_FILTER_LEN_DEFAULT, "current_filter_shift initializer");
// free-running count of PWM periods (current-loop ISR invocations), a timebase for
// the main loop that stays correct when a loop iteration overruns 1 ms
static volatile uint32_t pwm_period_count = 0;
static uint32_t voltage_filter_sum = 0;
// MAX_DUTYCYCLE_COMMAND / vbus in S0F16, refreshed once per ms so apply_voltage()
// needs no software divide per PWM period
static uint32_t duty_per_mv_s0f16 = 0;

#define VOLTAGE_FILTER_LEN (sizeof(voltage_filter) / sizeof(voltage_filter[0]))

static volatile size_t double_buffer_ind = 0;
static uint16_t current_data_buffer[2][20];
static uint32_t logging_2frame_avg_cur = 0;

static uint16_t adc_callback_ctr = 0;

static volatile bool flag_1ms = false;
static volatile uint16_t tick_1ms_count = 0;

// TIM3 (encoder counter) and the PWM period count, latched together at each
// 1 ms tick, so the main loop's speed estimate spans exactly the ticks no matter
// when in the pass it reads them
static volatile uint16_t tick_latch_enc_cnt = 0;
static volatile uint32_t tick_latch_pwm_periods = 0;

// current loop interrupt profiling, SysTick cycles
static volatile uint16_t prof_irq_max_cyc = 0;
static volatile uint16_t prof_irq_per_ms_max_cyc = 0;
static uint32_t prof_irq_this_ms_cyc = 0;

/**
 * @brief recompute the concurrent phase current estimates for a telemetry frame
 *
 * Called once per 1ms from the ADC/DMA callback rather than at the 40kHz sample
 * rate: every branch here contains a divide, which is a software routine on the
 * M0 and has no business running 40k times a second.
 *
 * @param avg_control_tap_ma frame-averaged reading from the tap the control
 *                           loop runs on, in mA
 */
// One frame's accumulators, handed from the current loop interrupt to the
// main loop at each 1 ms tick. The interrupt only copies them; the divides
// happen in pwm6step_update_current_estimates(). Doing them in the interrupt
// (plus the hall speed divide) stretched the tick's interrupt past a whole
// 25 us PWM period.
typedef struct CsFrameSnapshot {
    uint32_t alt_tap_accu;
    uint32_t alt_tap_samples;
    uint32_t duty_arr_accu;
    uint32_t duty_arr_samples;
    uint16_t avg_control_tap_ma;
} CsFrameSnapshot_t;

static volatile CsFrameSnapshot_t cs_frame_snapshot;
static volatile bool cs_frame_snapshot_ready = false;

// interrupt context, at the 1 ms tick
static void cs_snapshot_frame(uint16_t avg_control_tap_ma) {
    cs_frame_snapshot.alt_tap_accu = cs_alt_tap_accu;
    cs_frame_snapshot.alt_tap_samples = cs_alt_tap_samples;
    cs_frame_snapshot.duty_arr_accu = cs_duty_arr_accu;
    cs_frame_snapshot.duty_arr_samples = cs_duty_arr_samples;
    cs_frame_snapshot.avg_control_tap_ma = avg_control_tap_ma;
    cs_frame_snapshot_ready = true;

    cs_alt_tap_accu = 0;
    cs_alt_tap_samples = 0;
    cs_duty_arr_accu = 0;
    cs_duty_arr_samples = 0;
}

void pwm6step_update_current_estimates() {
    if (!cs_frame_snapshot_ready) {
        return;
    }

    // take the snapshot whole: the next tick may replace it
    __disable_irq();
    CsFrameSnapshot_t snap = {
        .alt_tap_accu = cs_frame_snapshot.alt_tap_accu,
        .alt_tap_samples = cs_frame_snapshot.alt_tap_samples,
        .duty_arr_accu = cs_frame_snapshot.duty_arr_accu,
        .duty_arr_samples = cs_frame_snapshot.duty_arr_samples,
        .avg_control_tap_ma = cs_frame_snapshot.avg_control_tap_ma,
    };
    cs_frame_snapshot_ready = false;
    __enable_irq();

    uint16_t avg_control_tap_ma = snap.avg_control_tap_ma;
    uint8_t flags = 0;

    uint16_t avg_alt_tap_ma = 0;
    if (snap.alt_tap_samples > 0) {
        avg_alt_tap_ma = (uint16_t) (snap.alt_tap_accu / snap.alt_tap_samples);
    }

    // Mean effective on-time over the frame. The current estimate is an average
    // over the frame, so the duty it gets divided by has to be an average over
    // the same window, not whatever duty happens to be commanded at frame close.
    uint16_t mean_d_arr = 0;
    if (snap.duty_arr_samples > 0) {
        mean_d_arr = (uint16_t) (snap.duty_arr_accu / snap.duty_arr_samples);
    }

#ifdef CS_SYNC_SAMPLING
    // the control loop runs on the pre-filter tap
    cs_est_unfilt_ma = avg_control_tap_ma;
    cs_est_filt_ma = avg_alt_tap_ma;
#else
    cs_est_filt_ma = avg_control_tap_ma;
    cs_est_unfilt_ma = avg_alt_tap_ma;
#endif

    cs_mean_duty_arr = mean_d_arr;

    ////////////////////////////////////////
    //  Phase 0: invert the duty weighting //
    ////////////////////////////////////////

#ifdef CS_SYNC_SAMPLING
    flags |= CCM_CS_FLAG_SYNC_SAMPLING;
#endif

    // Always derived from the filtered tap: that is the one carrying
    // D * I_phase, which is what the correction inverts. Under synchronous
    // sampling it is still computed, so the arithmetic estimate can be checked
    // against the directly measured phase current sitting next to it.
    if (mean_d_arr >= CS_DUTY_CORRECTION_MIN_ARR) {
        uint32_t corrected = ((uint32_t) cs_est_filt_ma * ARR_VALUE) / mean_d_arr;
        if (corrected > CS_MAX_REPORTABLE_MA) {
            corrected = CS_MAX_REPORTABLE_MA;
        }

        cs_est_duty_corrected_ma = (uint16_t) corrected;
        flags |= CCM_CS_FLAG_DUTY_CORR_VALID;
    } else {
        // duty is too small for the reciprocal to carry information, pass the
        // filtered value through and let the consumer see the cleared valid flag
        cs_est_duty_corrected_ma = cs_est_filt_ma;
    }

    ///////////////////////////////////////
    //  Phase 3: voltage model observer   //
    ///////////////////////////////////////

    // I = (D * V_bus - Ke * w) / R_loop
    int16_t vel_drads;
    bool vel_valid;
    if (use_external_vel_est) {
        vel_drads = external_vel_est_drads;
        vel_valid = external_vel_est_valid;
        flags |= CCM_CS_FLAG_VEL_SRC_EXT;
    } else {
        vel_drads = pwm6step_hall_get_rps_estimate();
        vel_valid = pwm6step_hall_rps_estimate_valid();
    }

    if (vel_valid) {
        flags |= CCM_CS_FLAG_VEL_EST_VALID;
    }

    if (commutation_lock_hall != 0) {
        flags |= CCM_CS_FLAG_COMMUTATION_LOCK;
    }

    cs_vel_est_used_drads = vel_drads;

    if (motor_output_enabled) {
        // applied motor voltage, derived from the duty actually programmed into
        // the timer rather than the commanded voltage
        int32_t applied_mv = ((int32_t) mean_d_arr * (int32_t) measured_vbus_voltage) / ARR_VALUE;

        // Only the magnitude of the velocity estimate is consumed. Whether the
        // back-EMF opposes or aids the applied voltage is decided by the halls,
        // which are the authority on which way the rotor is actually turning,
        // and which keeps this independent of the external estimate's sign
        // convention.
        int32_t bemf_mv = 0;
        if (vel_valid) {
            int32_t vel_mag = (vel_drads < 0) ? -((int32_t) vel_drads) : (int32_t) vel_drads;
            bemf_mv = ((int32_t) MOTOR_KE_MV_PER_DRAD_Q8 * vel_mag) >> 8;

            if (hall_detected_direction != commanded_motor_direction) {
                // plugging: the rotor is turning against the commanded direction,
                // so the back-EMF adds to the applied voltage instead of opposing it
                bemf_mv = -bemf_mv;
            }
        }

        // R is in milliohms, so mV / mohm needs a factor of 1000 to land in mA
        int32_t model_ma = ((applied_mv - bemf_mv) * 1000) / (int32_t) MOTOR_R_LOOP_MOHM;
        if (model_ma > CS_MAX_REPORTABLE_MA) {
            model_ma = CS_MAX_REPORTABLE_MA;
        } else if (model_ma < -CS_MAX_REPORTABLE_MA) {
            model_ma = -CS_MAX_REPORTABLE_MA;
        }

        cs_est_model_ma = (int16_t) model_ma;
        flags |= CCM_CS_FLAG_MODEL_VALID;
    } else {
        cs_est_model_ma = 0;
    }

    cs_flags = flags;
}

/**
 * should be called at 40Khz
 */
// void ADC1_IRQHandler() {
void DMA1_Channel1_IRQHandler() {
    const uint32_t prof_irq_start = time_cyc_now();

    // clear DMA interrupt flags
    DMA1->IFCR = DMA_IFCR_CGIF1;

    // clear ADC converstion flags
	ADC1->ISR = ADC_ISR_EOSMP | ADC_ISR_EOC | ADC_ISR_EOSEQ | ADC_ISR_OVR;

    // read current
    Uint32FixedPoint_t current_measurement = currsen_get_shunt_current_ma();  // U15
    // we need to normalize some values so the fixed point arith has reasonable intermediate computation sizes (32bit)
    // quantize current_measurement to 4096 (12 bits)
    // Max current the sense network should read is ~9A -> 9000mA
    if (current_measurement > 9000) {
        current_measurement = 9000;
    }

    // filter current: moving average of current_filter_mask + 1 samples at
    // 40 kHz, delay (N - 1) / 2 samples (388 us at the default N = 32)
    // running sum: O(1) per sample instead of re-summing all taps (this ISR runs at
    // 40 kHz on an M0 and was using ~75% of the CPU)
    current_filter_sum += (uint32_t) current_measurement - current_filter[current_filter_ind];
    current_filter[current_filter_ind++] = (uint16_t) current_measurement;
    current_filter_ind &= current_filter_mask;

    Uint32FixedPoint_t avg_current = current_filter_sum >> current_filter_shift;

    measured_current = avg_current;

    // update bus voltage

    uint16_t vbus_mv = currsen_get_vbus_voltage_mv();
    // measured_vbus_voltage = vbus_mv;

    voltage_filter_sum += (uint32_t) vbus_mv - voltage_filter[voltage_filter_index];
    voltage_filter[voltage_filter_index++] = vbus_mv;
    voltage_filter_index &= (VOLTAGE_FILTER_LEN - 1);

    uint32_t average_bus_voltage = voltage_filter_sum / VOLTAGE_FILTER_LEN;

    measured_vbus_voltage = average_bus_voltage;

    // quantize average current to 0-4096 for PID loop
    // S15F0 * S0F16 = S15F16 >> 19 = S12F0
    Uint32FixedPoint_t qtz_current = (avg_current * S0F16_4096_OVER_9000) >> 16;

    // update PID, maps current to voltage
    //
    // Only while the loop is driving the motor. With the output off (or in duty
    // or voltage mode) the measured current is ~0, so any setpoint left in the
    // controller is a standing error, and integrating it winds eI up to kI_max
    // (full scale) within tens of ms. The next enable then starts at full bus
    // voltage until eI unwinds: on the bench, 9 A for ~3 ms against a 380 mA
    // setpoint. Holding the controller at rest makes every enable start from 0.
    Int32FixedPoint_t voltage_sp = 0;
    if (motor_control_mode == CURRENT && motor_output_enabled) {
        fxptpi_calculate(&current_controller, qtz_current, 0);
        voltage_sp = fxptpi_get_output(&current_controller);
        if (voltage_sp < 0) {
            voltage_sp = 0;
        }
    } else {
        current_controller.eI = 0;
        current_controller.output = 0;
        current_controller.overload = false;
    }

    // TODO scale voltage_sp back up to 25200mV
    // note: set_voltage will need to compute a scale from measured voltage
    // as a the actual max the PWM is commanding, to the DC
    // as we've observed, the RPM/power output is quite different from
    // max battery to minimum and certainly if the voltage further dips under load
    // we want to correct for this 

    // scale from 4096 -> battery voltage
    uint16_t voltage_sp_mv = ((uint32_t) voltage_sp * BATTERY_VOLTAGE_MV) >> 12;

    // if we're not in CURRENT mode, then the user has directly set the voltage/dc via the public function
    // in that case, this callback is collecting logging data and averaging/update bus voltage for VOLTAGE mode
    if (motor_control_mode == CURRENT) {
        set_voltage(voltage_sp_mv);    
    }

    if (motor_control_mode == VOLTAGE || motor_control_mode == CURRENT) {
        int32_t desired_dv = ((int32_t) last_voltage_command_mv) - dvdt_limited_voltage_command_mv;
        // limit dvVt bandwidth to 8Khz (40kHz / 5)
        // 25200 mV / 5 = 5040
        if (desired_dv < -5040) {
            desired_dv = -5040;
        } else if (desired_dv > 5040) {
            desired_dv = 5040;
        }

        dvdt_limited_voltage_command_mv += desired_dv;

        // should never happen, but would be bad if it did
        if (dvdt_limited_voltage_command_mv < 0) {
            dvdt_limited_voltage_command_mv = 0;
        }

        apply_voltage((uint16_t) dvdt_limited_voltage_command_mv);
    }

    if ((adc_callback_ctr & 0x1) == 0) {
        logging_2frame_avg_cur = avg_current;
    } else {
        current_data_buffer[double_buffer_ind][adc_callback_ctr / 2] = (uint16_t) ((logging_2frame_avg_cur + (uint32_t) avg_current) >> 1);
    }

    // accumulate the effective on-time so the estimators can divide the frame
    // average by the duty that was actually applied across the frame
    cs_duty_arr_accu += (uint32_t) (ARR_VALUE - current_duty_cycle);
    cs_duty_arr_samples++;

    // accumulate the tap the control loop is not running on
#ifdef CS_SYNC_SAMPLING
    cs_alt_tap_accu += (uint32_t) currsen_get_shunt_current_filt_ma();
#else
    cs_alt_tap_accu += (uint32_t) currsen_get_shunt_current_unfilt_ma();
#endif
    cs_alt_tap_samples++;

    // Refresh the duty-per-mV reciprocal once per ms, half way through the ms
    // rather than at the tick: the tick's interrupt already carries the frame
    // bookkeeping and is the longest one, and this is a software divide.
    if (adc_callback_ctr == (PWM_FREQ_HZ / 1000) / 2 && measured_vbus_voltage > 0) {
        duty_per_mv_s0f16 = ((uint32_t) MAX_DUTYCYCLE_COMMAND << 16) / (uint32_t) measured_vbus_voltage;
    }

    pwm_period_count++;
    adc_callback_ctr++;
    if (adc_callback_ctr == PWM_FREQ_HZ / 1000) {
        tick_latch_enc_cnt = (uint16_t) TIM3->CNT;
        tick_latch_pwm_periods = pwm_period_count;
        flag_1ms = true;
        tick_1ms_count++;

        uint16_t prof_ms_cyc = time_cyc_sat_u16(prof_irq_this_ms_cyc);
        if (prof_ms_cyc > prof_irq_per_ms_max_cyc) {
            prof_irq_per_ms_max_cyc = prof_ms_cyc;
        }
        prof_irq_this_ms_cyc = 0;

        cs_snapshot_frame((uint16_t) avg_current);

        adc_callback_ctr = 0;
        double_buffer_ind = (double_buffer_ind + 1) & 0x1;
    }

    trigger_commutation();

    // profiling: this interrupt's duration, and its total over the 1 ms tick.
    // The tick boundary above closes the previous ms before this sample is
    // added, so each ms total covers PWM_FREQ_HZ / 1000 interrupts.
    uint16_t prof_irq_cyc = time_cyc_sat_u16(time_cyc_since(prof_irq_start));
    if (prof_irq_cyc > prof_irq_max_cyc) {
        prof_irq_max_cyc = prof_irq_cyc;
    }
    prof_irq_this_ms_cyc += prof_irq_cyc;
}

/**
 * @brief 
 * 
 */
static void perform_commutation_cycle() {
    hall_recorded_state_on_transition = read_hall();

    uint8_t cw_expected_transition = cw_expected_hall_transition_table[prev_hall_value];
    uint8_t ccw_expected_transition = ccw_expected_hall_transition_table[prev_hall_value];


    if (hall_recorded_state_on_transition == cw_expected_transition) {
        hall_detected_direction = CLOCKWISE;
    } else if (hall_recorded_state_on_transition == ccw_expected_transition) {
        hall_detected_direction = COUNTER_CLOCKWISE;
    }
    // else: ambiguous (error state or no movement) — keep last known direction

    if (hall_recorded_state_on_transition != prev_hall_value
            && hall_recorded_state_on_transition != cw_expected_transition
            && hall_recorded_state_on_transition != ccw_expected_transition) {
        hall_transition_error_count++;
    } else if (motor_errors.invalid_transitions > 0) {
        hall_transition_error_count--;
    }

    // latch transition error
    if (hall_transition_error_count >= HALL_TRANSITION_ERROR_THRESHOLD) {
        motor_errors.invalid_transitions = true;
    }

    // update prev hall value
    prev_hall_value = hall_recorded_state_on_transition;

    // check for errors
    if (motor_errors.hall_power || motor_errors.hall_disconnected) { // || motor_errors.invalid_transitions) {
        set_commutation_estop();
        return;
    } 
    
    set_commutation_for_hall(hall_recorded_state_on_transition, false);
}

/**
 * @brief reads the hall value from the pins
 * 
 * @return uint8_t 
 */
// hall state straight from the pins, no error accounting
static uint8_t read_hall_raw() {
    return (uint8_t) (GPIOA->IDR & (GPIO_IDR_2 | GPIO_IDR_1 | GPIO_IDR_0));
}

static uint8_t read_hall() {
    uint8_t hall_value = read_hall_raw();
    
    // check if hall sensor is floating/disconnected, all lines will be 1, 3b'111 = 7
    if (hall_value == 0x7) {
        hall_disconnect_error_count += HALL_DISCONNECT_ERROR_INCREMENT;
        if (hall_disconnect_error_count > HALL_DISCONNECT_MAX_ACCU_ERROR) {
            hall_disconnect_error_count = HALL_DISCONNECT_MAX_ACCU_ERROR;
        }
    } else if (hall_disconnect_error_count > 0) {
        hall_disconnect_error_count -= HALL_DISCONNECT_ERROR_CLEAR_DECREMENT;
    }

    // check if hall sensor has a power error, pullups will fail all lines will be 0, 3b'000 = 7
    if (hall_value == 0x0) {
        hall_power_error_count += HALL_POWER_ERROR_INCREMENT;
        if (hall_power_error_count > HALL_POWER_MAX_ACCU_ERROR) {
            hall_power_error_count = HALL_POWER_MAX_ACCU_ERROR;
        }
    } else if (hall_power_error_count > 0) {
        hall_power_error_count -= HALL_POWER_ERROR_CLEAR_DECREMENT;
    }

    // update error flags
    motor_errors.hall_power = hall_power_error_count > HALL_POWER_ERROR_THRESHOLD;
    motor_errors.hall_disconnected = hall_disconnect_error_count > HALL_DISCONNECT_ERROR_THRESHOLD;

    return hall_value;
}

/**
 * @brief stages com values for estop
 * 
 */
static void set_commutation_estop() {
    set_commutation_for_hall(0, true);
}

/**
 * @brief sets channel duty cycles, and stages enables for COM event
 * 
 * @param hall_state 
 */
static void set_commutation_for_hall(uint8_t hall_state, bool estop) {
    bool *commutation_values;
    if (estop) {
        // use whatever error mode was selected for the tables
        commutation_values = cw_commutation_table[ESTOP_COMMUTATION_INDEX];
    } else if (!motor_output_enabled) {
        commutation_values = cw_commutation_table[COAST_COMMUTATION_INDEX];
    } else if (commutation_lock_hall != 0) {
        // profiling: hold one step whatever the rotor does. Direction does not
        // apply; the step's field is fixed and the current is a magnitude.
        commutation_values = cw_commutation_table[commutation_lock_hall];
    } else {
        if (commanded_motor_direction == CLOCKWISE) {
            commutation_values = cw_commutation_table[hall_state];
        } else {
            commutation_values = ccw_commutation_table[hall_state];
        }
    }

    bool phase1_low  = commutation_values[0];
    bool phase1_high = commutation_values[1];
    bool phase2_low  = commutation_values[2];
    bool phase2_high = commutation_values[3];
    bool phase3_low  = commutation_values[4];
    bool phase3_high = commutation_values[5];


    // uint16_t ccer = 0;
    uint16_t ccer = CCER_TIM4_ADC_TRIG;
    uint16_t ccmr1 = 0;
    uint16_t ccmr2 = CCMR2_TIM4_ADC_TRIG;

    if (phase1_low) {
        ccmr1 |= CCMR1_PHASE1_LOW;
        ccer |= CCER_PHASE1_LOW;
    } else if (phase1_high) {
        ccmr1 |= CCMR1_PHASE1_PWM;
        ccer |= CCER_PHASE1_PWM;
    } else {
        ccmr1 |= CCMR1_PHASE1_OFF;
        ccer |= CCER_PHASE1_OFF;
    }

    if (phase2_low) {
        ccmr1 |= CCMR1_PHASE2_LOW;
        ccer |= CCER_PHASE2_LOW;
    } else if (phase2_high) {
        ccmr1 |= CCMR1_PHASE2_PWM;
        ccer |= CCER_PHASE2_PWM;
    } else {
        ccmr1 |= CCMR1_PHASE2_OFF;
        ccer |= CCER_PHASE2_OFF;
    }

    if (phase3_low) {
        ccmr2 |= CCMR2_PHASE3_LOW;
        ccer |= CCER_PHASE3_LOW;
    } else if (phase3_high) {
        ccmr2 |= CCMR2_PHASE3_PWM;
        ccer |= CCER_PHASE3_PWM;
    } else {
        ccmr2 |= CCMR2_PHASE3_OFF;
        ccer |= CCER_PHASE3_OFF;
    }

    TIM1->CCMR1 = ccmr1;
    TIM1->CCMR2 = ccmr2;
    TIM1->CCER = ccer;
}

/**
 * @brief trigger a hardware commutation in TIM1
 * 
 */
static void trigger_commutation() {
    TIM1->EGR |= TIM_EGR_COMG;
}

void TIM1_BRK_UP_TRG_COM_IRQHandler() {
    void;
}

void TIM1_CC_IRQHandler() {
    GPIOB->BSRR |= GPIO_BSRR_BS_9;
    TIM1->SR &= ~(TIM_SR_CC4IF);
}

////////////////////////
//  Public Functions  //
////////////////////////

/**
 * @brief sets up the pins and timer peripherials associated with the pins 
 * 
 */
void pwm6step_setup(const FixedPointS12F4_PiConstants_t *initial_current_pi_constants) {
    // setup current PI controller
    current_pi_constants = *initial_current_pi_constants;
    fxptpi_initialize(&current_controller, &current_pi_constants);

    pwm6step_setup_commutation_timer();
    pwm6step_setup_hall_timer();

    // Arm TIM2 UIE unconditionally at init so hall transitions drive commutation
    // without any first-command special-case logic.
    TIM2->DIER = TIM_DIER_UIE;
    TIM2->EGR  = TIM_EGR_UG;
    trigger_commutation();
}

/**
 * 
 */
void pwm6step_set_direction(MotorDirection_t motor_direction) {
    if (INVERT_MOTOR_DIRECTION) {
        if (motor_direction == COUNTER_CLOCKWISE) {
            motor_direction = CLOCKWISE;
        } else {
            motor_direction = COUNTER_CLOCKWISE;
        }
    }

    commanded_motor_direction = motor_direction;
}

static void set_duty_cycle(uint16_t duty_cycle) {
    // current_duty_cycle is unsigned, so an over-range command wraps the
    // subtraction below to ~65k. That lands CCR1/2/3 far above ARR, and in PWM
    // mode 2 the compare never matches, so the output goes dead and stays dead
    // until something else rewrites duty. apply_voltage() can get here over
    // range whenever the commanded voltage outruns measured_vbus_voltage, so
    // clamp rather than trusting the caller.
    if (duty_cycle > MAX_DUTYCYCLE_COMMAND) {
        duty_cycle = MAX_DUTYCYCLE_COMMAND;
    }

    current_duty_cycle = ARR_VALUE - MAP_MAX_DUTY_TO_ARR_DUTY(duty_cycle);
    // current_duty_cycle = MAP_MAX_DUTY_TO_ARR_DUTY(duty_cycle);

    // set drive registers
    TIM1->CCR1 = current_duty_cycle;
    TIM1->CCR2 = current_duty_cycle;
    TIM1->CCR3 = current_duty_cycle;

#ifdef CS_SYNC_SAMPLING
    // Move the ADC trigger with duty so it lands inside the on-window. PWM mode
    // 2 puts the on-time around the counter peak, spanning (CCR, ARR] on the
    // up-ramp, so the sample point is CCR + (ARR - CCR) * NUM / DEN. The fixed
    // trigger used without this gate sits near the counter trough, which is deep
    // in freewheel where the shunt carries nothing.
    uint32_t ccr4 = (((uint32_t) current_duty_cycle * (CS_SYNC_TRIGGER_DEN - CS_SYNC_TRIGGER_NUM))
            + ((uint32_t) ARR_REG_VALUE * CS_SYNC_TRIGGER_NUM)) / CS_SYNC_TRIGGER_DEN;

    // a compare value at or above ARR_REG_VALUE never matches, so the trigger
    // would stop firing entirely
    if (ccr4 >= ARR_REG_VALUE) {
        ccr4 = ARR_REG_VALUE - 1;
    }

    TIM1->CCR4 = (uint16_t) ccr4;
#endif
}

/**
 * @brief 
 * 
 * @param duty_cycle_arr 
 */
/**
 * @brief re-select the commutation pattern after the output is enabled or the
 * commanded direction changes.
 *
 * The pattern is otherwise only updated on a hall edge. A stalled rotor makes no
 * edges, so after a direction change while enabled it would keep driving the old
 * direction's pattern, i.e. produce torque the wrong way until it is pushed past
 * a hall edge (seen as wheels holding ~1-1.5 A while the robot does not move).
 * The hall ISR also commutes, so do this with interrupts off.
 */
static void refresh_commutation_if_needed(bool was_enabled, MotorDirection_t prev_direction) {
    // Rewrite the phase pattern whenever the output turns on or off, or the
    // direction changes while on; otherwise it would only change at the next
    // hall edge:
    //  - on, or direction change: a stalled rotor gets no hall edge, so it kept
    //    the old direction's pattern and was driven the wrong way (3ea07ff1).
    //  - off: the last drive pattern at zero duty has two low sides on, a
    //    shorted winding, so a stopped wheel braked until pushed one hall step.
    //    set_commutation_for_hall() picks coast while the output is disabled.
    bool enable_changed = (was_enabled != motor_output_enabled);
    bool direction_changed = motor_output_enabled && (commanded_motor_direction != prev_direction);
    if (!enable_changed && !direction_changed) {
        return;
    }

    // Only the pattern: perform_commutation_cycle() also runs the hall error
    // filters and the transition check, and running those every time the
    // command chattered around zero bled down the transition error count and
    // over-sampled the hall fault filters. The hall interrupt keeps owning them.
    __disable_irq();
    if (motor_errors.hall_power || motor_errors.hall_disconnected) {
        set_commutation_estop();
    } else {
        set_commutation_for_hall(read_hall_raw(), false);
    }
    trigger_commutation();
    __enable_irq();
}

void pwm6step_set_duty_cycle(int16_t duty_cycle) {
    MotorDirection_t prev_direction = commanded_motor_direction;
    if (duty_cycle < 0) {
        pwm6step_set_direction(COUNTER_CLOCKWISE);
    } else {
        pwm6step_set_direction(CLOCKWISE);
    }

    // public function was called, set control mode to duty direct
    motor_control_mode = DUTY;
    // leaving current mode: drop the current setpoint so it can't come back stale
    fxptpi_setpoint(&current_controller, 0);

    uint16_t duty_cycle_abs = abs(duty_cycle);
    bool was_enabled = motor_output_enabled;
    motor_output_enabled = (duty_cycle_abs > 0);
    set_duty_cycle(duty_cycle_abs);

    refresh_commutation_if_needed(was_enabled, prev_direction);
}

void pwm6step_set_duty_cycle_f(float duty_cycle_pct) {
    // Keep the sign: this used to cast to uint16_t, which for a negative value
    // is undefined (ARM soft-float gives 0), so negative duty did nothing. It
    // also set the direction itself first, which hid the direction change from
    // pwm6step_set_duty_cycle()'s commutation refresh.
    float duty = duty_cycle_pct * (float) MAX_DUTYCYCLE_COMMAND;
    if (duty > (float) MAX_DUTYCYCLE_COMMAND) {
        duty = (float) MAX_DUTYCYCLE_COMMAND;
    } else if (duty < -(float) MAX_DUTYCYCLE_COMMAND) {
        duty = -(float) MAX_DUTYCYCLE_COMMAND;
    }

    pwm6step_set_duty_cycle((int16_t) duty);
}

static void apply_voltage(uint16_t voltage_mv) {
    // scale from mv to max duty
    uint32_t voltage_scaled_to_dc = ((uint32_t) voltage_mv * duty_per_mv_s0f16) >> 16;
    set_duty_cycle(voltage_scaled_to_dc);
}

static void set_voltage(uint16_t voltage_mv) {
    // we can't command more than the battery can currently offer
    // set it to the max we can offer (gets more effective PWM range
    // at the top end)
    if (voltage_mv > measured_vbus_voltage) {
        voltage_mv = measured_vbus_voltage;
    }

    last_voltage_command_mv = voltage_mv;
}

void pwm6step_set_voltage(int16_t voltage_mv) {
    MotorDirection_t prev_direction = commanded_motor_direction;
    if (voltage_mv < 0) {
        pwm6step_set_direction(COUNTER_CLOCKWISE);
    } else {
        pwm6step_set_direction(CLOCKWISE);
    }

    // public function was called, set control mode to voltage
    motor_control_mode = VOLTAGE;
    // leaving current mode: drop the current setpoint so it can't come back stale
    fxptpi_setpoint(&current_controller, 0);

    uint16_t abs_voltage_mv = (uint16_t) abs((int) voltage_mv);
    bool was_enabled = motor_output_enabled;
    motor_output_enabled = (abs_voltage_mv > 0);
    set_voltage(abs_voltage_mv);

    refresh_commutation_if_needed(was_enabled, prev_direction);
}

static void set_current(uint16_t current_ma) {
    // map current_ma to 4096
    Uint16FixedPoint_t scaled_current = (current_ma * S0F16_4096_OVER_9000) >> 16;
    fxptpi_setpoint(&current_controller, (Int16FixedPoint_t) scaled_current);
}

void pwm6step_set_current(int16_t current_ma) {
    MotorDirection_t prev_direction = commanded_motor_direction;
    if (current_ma < 0) {
        pwm6step_set_direction(COUNTER_CLOCKWISE);
    } else if (current_ma > 0) {
        pwm6step_set_direction(CLOCKWISE);
    }

    motor_control_mode = CURRENT;

    uint16_t abs_current_ma = (uint16_t) abs((int) current_ma);
    bool was_enabled = motor_output_enabled;
    motor_output_enabled = (abs_current_ma > 0);
    set_current(abs_current_ma);

    refresh_commutation_if_needed(was_enabled, prev_direction);
}

bool pwm6step_current_pi_constants_valid(const FixedPointS12F4_PiConstants_t *c) {
    return c->kP >= 0 && c->kP <= CURRENT_PI_KP_MAX
        && c->kI >= 0 && c->kI <= CURRENT_PI_KI_MAX
        && c->kI_max >= 0 && c->kI_max <= FixedPointS12_MAX
        && c->kI_min <= 0 && c->kI_min >= FixedPointS12_MIN
        && c->anti_jitter_thresh >= 0 && c->anti_jitter_thresh <= CURRENT_PI_ANTI_JITTER_MAX;
}

bool pwm6step_set_current_pi_constants(const FixedPointS12F4_PiConstants_t *c) {
    // only with the output off, so a gain change never lands on a running loop
    if (motor_output_enabled || !pwm6step_current_pi_constants_valid(c)) {
        return false;
    }

    FixedPointS12F4_PiConstants_t next = *c;
    // anti_jitter_thresh_inv is derived here so the pair can never disagree.
    // S0F12: 4096 / thresh, and thresh >= 1 keeps it <= 4096.
    next.anti_jitter_thresh_inv = next.anti_jitter_thresh > 0 ? (4096 / next.anti_jitter_thresh) : 0;

    // the current loop interrupt reads the constants and the controller state
    __disable_irq();
    current_pi_constants = next;
    current_controller.eI = 0;
    current_controller.output = 0;
    current_controller.overload = false;
    __enable_irq();

    return true;
}

bool pwm6step_set_commutation_lock(uint8_t hall_code) {
    // only with the output off, so the step never changes under current
    if (motor_output_enabled || hall_code > 6) {
        return false;
    }
    commutation_lock_hall = hall_code;
    return true;
}

uint8_t pwm6step_get_commutation_lock() {
    return commutation_lock_hall;
}

bool pwm6step_set_current_filter_len(uint32_t len) {
    uint32_t shift = 0;
    while ((1U << shift) < len) {
        shift++;
    }
    // a power of two in range, and only with the output off: the average
    // restarts from empty, which would be a current step under load
    if (motor_output_enabled || len < CCM_CURRENT_FILTER_LEN_MIN
            || len > CCM_CURRENT_FILTER_LEN_MAX || (1U << shift) != len) {
        return false;
    }

    __disable_irq();
    for (size_t i = 0; i < CCM_CURRENT_FILTER_LEN_MAX; i++) {
        current_filter[i] = 0;
    }
    current_filter_ind = 0;
    current_filter_sum = 0;
    current_filter_mask = len - 1;
    current_filter_shift = shift;
    // gains are tuned for one filter delay; start the loop from rest
    current_controller.eI = 0;
    current_controller.output = 0;
    current_controller.overload = false;
    __enable_irq();

    return true;
}

uint32_t pwm6step_get_current_filter_len() {
    return current_filter_mask + 1;
}

void pwm6step_get_current_pi_constants(FixedPointS12F4_PiConstants_t *out) {
    __disable_irq();
    *out = current_pi_constants;
    __enable_irq();
}

uint32_t pwm6step_get_pwm_period_count() {
    return pwm_period_count;
}

void pwm6step_get_tick_latch(uint16_t *enc_cnt, uint32_t *pwm_periods) {
    __disable_irq();
    *enc_cnt = tick_latch_enc_cnt;
    *pwm_periods = tick_latch_pwm_periods;
    __enable_irq();
}

uint16_t pwm6step_get_1ms_tick_count() {
    return tick_1ms_count;
}

uint16_t pwm6step_prof_take_irq_max_cyc() {
    __disable_irq();
    uint16_t v = prof_irq_max_cyc;
    prof_irq_max_cyc = 0;
    __enable_irq();
    return v;
}

uint16_t pwm6step_prof_take_irq_per_ms_cyc() {
    __disable_irq();
    uint16_t v = prof_irq_per_ms_max_cyc;
    prof_irq_per_ms_max_cyc = 0;
    __enable_irq();
    return v;
}

bool pwm6step_1ms_flag() {
    if (flag_1ms) {
        flag_1ms = false;
        return true;
    }

    return false;
}


bool pwm6step_hall_rps_estimate_valid() {
    if (!hall_speed_estimate_valid) return false;
    if (motor_errors.hall_power || motor_errors.hall_disconnected) return false;
    // Stale if TIM2->CNT has exceeded 100ms since last hall edge.
    // TIM2->CNT resets to 0 on each transition (slave reset mode).
    return TIM2->CNT < (F_SYS_CLK_HZ / 10);
}

// drad/s = HALL_DRADS_TICKS_NUMERATOR / (TIM2 ticks between hall edges)
#define HALL_DRADS_TICKS_NUMERATOR ((uint32_t) (((uint64_t) F_SYS_CLK_HZ * 63ULL) / (6ULL * MOTOR_POLE_PAIRS)))
_Static_assert(((uint64_t) F_SYS_CLK_HZ * 63ULL) / (6ULL * MOTOR_POLE_PAIRS) <= UINT32_MAX,
        "hall speed numerator must fit 32 bits");

int16_t pwm6step_hall_get_rps_estimate() {
    if (!pwm6step_hall_rps_estimate_valid()) return 0;
    uint32_t ticks = hall_last_transition_ticks;
    if (ticks == 0) return 0;
    // 6 transitions/electrical rev, MOTOR_POLE_PAIRS elec-revs/mech-rev, 10*2pi drad/rev.
    // 63 = round(10 * 2 * pi). The constant part is folded at compile time so
    // this is a 32 bit divide: the 64 bit divide it replaced is a ~30 us
    // software routine on the M0, and this runs inside the current loop
    // interrupt (cs_update_estimates) whenever the rotor is turning, which
    // stretched that interrupt past a whole 25 us PWM period.
    int32_t drads = (int32_t) (HALL_DRADS_TICKS_NUMERATOR / ticks);
    if (hall_detected_direction == COUNTER_CLOCKWISE) drads = -drads;
    if (INVERT_MOTOR_DIRECTION) drads = -drads;
    if (drads >  INT16_MAX) drads = INT16_MAX;
    if (drads <  INT16_MIN) drads = INT16_MIN;
    return (int16_t)drads;
}

void pwm6step_set_external_vel_est(int16_t vel_drads, bool valid) {
    external_vel_est_drads = vel_drads;
    external_vel_est_valid = valid;
}

void pwm6step_set_vel_est_source_external(bool use_external) {
    use_external_vel_est = use_external;
}

bool pwm6step_get_vel_est_source_external() {
    return use_external_vel_est;
}

const uint16_t pwm6step_get_current_est_filt_ma() {
    return cs_est_filt_ma;
}

const uint16_t pwm6step_get_current_est_unfilt_ma() {
    return cs_est_unfilt_ma;
}

const uint16_t pwm6step_get_current_est_duty_corrected_ma() {
    return cs_est_duty_corrected_ma;
}

const int16_t pwm6step_get_current_est_model_ma() {
    return cs_est_model_ma;
}

const int16_t pwm6step_get_vel_est_used_drads() {
    return cs_vel_est_used_drads;
}

const uint16_t pwm6step_get_mean_duty_arr() {
    return cs_mean_duty_arr;
}

const uint8_t pwm6step_get_current_sense_flags() {
    return cs_flags;
}

const MotorErrors_t pwm6step_get_motor_errors() {
    return motor_errors;
}

const uint16_t pwm6step_get_current_measurement() {
    return measured_current;
}

const uint16_t* pwm6step_get_current_log() {
    // use the inactive buffer
    return current_data_buffer[!double_buffer_ind];
}

const uint16_t pwm6step_get_vbus_voltage() {
    return measured_vbus_voltage;
}  

const uint16_t pwm6step_get_voltage_command() {
    return last_voltage_command_mv;
}

