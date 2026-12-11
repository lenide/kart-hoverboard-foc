/*
* This file is part of the hoverboard-firmware-hack project.
*
* Copyright (C) 2017-2018 Rene Hopf <renehopf@mac.com>
* Copyright (C) 2017-2018 Nico Stute <crinq@crinq.de>
* Copyright (C) 2017-2018 Niklas Fauth <niklas.fauth@kit.fail>
* Copyright (C) 2019-2020 Emanuel FERU <aerdronix@gmail.com>
*
* This program is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* This program is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

#include <stdio.h>
#include <stdlib.h> // for abs()
#include "stm32f1xx_hal.h"
#include "defines.h"
#include "setup.h"
#include "config.h"
#include "util.h"
#include "BLDC_controller.h"      /* BLDC's header file */
#include "rtwtypes.h"
#include "comms.h"
#include "kartlink.h"

#if defined(DEBUG_I2C_LCD) || defined(SUPPORT_LCD)
#include "hd44780.h"
#endif

void SystemClock_Config(void);

//------------------------------------------------------------------------
// Global variables set externally
//------------------------------------------------------------------------
extern TIM_HandleTypeDef htim_left;
extern TIM_HandleTypeDef htim_right;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern volatile adc_buf_t adc_buffer;
#if defined(DEBUG_I2C_LCD) || defined(SUPPORT_LCD)
  extern LCD_PCF8574_HandleTypeDef lcd;
  extern uint8_t LCDerrorFlag;
#endif

extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;

volatile uint8_t uart_buf[200];

// Matlab defines - from auto-code generation
//---------------
extern P    rtP_Left;                   /* Block parameters (auto storage) */
extern P    rtP_Right;                  /* Block parameters (auto storage) */
extern ExtY rtY_Left;                   /* External outputs */
extern ExtY rtY_Right;                  /* External outputs */
extern ExtU rtU_Left;                   /* External inputs */
extern ExtU rtU_Right;                  /* External inputs */
//---------------

extern uint8_t     inIdx;               // input index used for dual-inputs
extern uint8_t     inIdx_prev;
extern InputStruct input1[];            // input structure
extern InputStruct input2[];            // input structure

extern int16_t speedAvg;                // Average measured speed
extern int16_t speedAvgAbs;             // Average measured speed in absolute
extern volatile uint32_t timeoutCntGen; // Timeout counter for the General timeout (PPM, PWM, Nunchuk)
extern volatile uint8_t  timeoutFlgGen; // Timeout Flag for the General timeout (PPM, PWM, Nunchuk)
extern uint8_t timeoutFlgADC;           // Timeout Flag for for ADC Protection: 0 = OK, 1 = Problem detected (line disconnected or wrong ADC data)
extern uint8_t timeoutFlgSerial;        // Timeout Flag for Rx Serial command: 0 = OK, 1 = Problem detected (line disconnected or wrong Rx data)

extern volatile int pwml;               // global variable for pwm left. -1000 to 1000
extern volatile int pwmr;               // global variable for pwm right. -1000 to 1000

extern uint8_t enable;                  // global variable for motor enable

extern int16_t batVoltage;              // global variable for battery voltage

#if defined(REGEN_LIMIT_ENABLE) && (CTRL_TYP_SEL == FOC_CTRL) && (CTRL_MOD_REQ == TRQ_MODE)
  #define REGEN_ACTIVE
  #if REGEN_V_DERATE >= REGEN_V_MAX
    #error "REGEN_V_DERATE must be lower than REGEN_V_MAX"
  #endif
  #if REGEN_V_ABS < REGEN_V_MAX
    #error "REGEN_V_ABS must not be lower than REGEN_V_MAX"
  #endif
  #ifdef REGEN_DISSIPATE_ENABLE
    #if !FIELD_WEAK_ENA
      #error "REGEN_DISSIPATE_ENABLE needs FIELD_WEAK_ENA 1"
    #endif
    #if (REGEN_DISS_ID_CONT > REGEN_DISS_ID_MAX) || (REGEN_DISS_ID_MAX > I_MOT_MAX)
      #error "Check REGEN_DISS_ID_CONT <= REGEN_DISS_ID_MAX <= I_MOT_MAX"
    #endif
    #if (REGEN_DISS_RPM_LO >= REGEN_DISS_RPM_HI) || (REGEN_DISS_RPM_LO < 1)
      #error "Check 1 <= REGEN_DISS_RPM_LO < REGEN_DISS_RPM_HI"
    #endif
    #define DISS_ID_UNIT    (A2BIT_CONV << 4)                // fixdt(1,16,4) per A
    #define DISS_RAMP_UP    40                               // [fixdt per 5 ms] 0.05 A per 5 ms -> 10 A in 1 s
    #define DISS_RAMP_DN    320                              // [fixdt per 5 ms] 0.4 A per 5 ms when not braking -> 0 A in 125 ms
    #define DISS_HEAT_BUDGET ((int32_t)(REGEN_DISS_ID_MAX * REGEN_DISS_ID_MAX - REGEN_DISS_ID_CONT * REGEN_DISS_ID_CONT) * 100 * REGEN_DISS_HEAT_TIME * 200)
    static int32_t dissIdFix = 0;                            // d-current [fixdt(1,16,4)]
    static int32_t dissHeat  = 0;                            // I2t accumulator [(0.1 A)^2 * 5 ms]
    static uint8_t dissOn    = 0;                            // 1 = controller field weakening parameters are switched to dissipation
    static int16_t dissSave[5];                              // saved FW parameters while dissipating
    int16_t        regenDissId = 0;                          // d-current [A*10], for debugging
  #endif
  static int32_t regenVRest    = 0;                          // Battery voltage before the brake started [V*100]
  extern volatile int32_t curDC_sumFilt;  // 64 * low-pass filtered (curL_DC + curR_DC), from bldc.c ISR
  extern volatile int32_t batFastFilt;    // 512 * fast low-pass filtered battery ADC (tau ~32 ms), from bldc.c ISR
  static int32_t regenLimFixdt = REGEN_LIM_MARGIN << 4;  // Brake limit [cmd] in fixdt(1,32,4)
  int16_t        regenCurr     = 0;                      // Measured regen (charge) current [A*100], for debugging
  int16_t        regenBatCurr  = 0;                      // Filtered battery current [A*100], + discharge / - charge (feedback)
  uint8_t        regenLimiting = 0;                      // 1 = the regen limit cuts the requested brake (feedback)
  int16_t        regenVolt     = 0;                      // Fast battery voltage [V*100], for debugging
  int8_t         regenDcSign   = REGEN_DC_SIGN;          // Shunt sign (+1/-1) so that discharge is positive. Learned at runtime
  uint8_t        regenSignLearned = 0;                   // 1 = sign confirmed while driving
  static int16_t regenSignCnt  = 0;                      // Evidence counter for the sign detection
  #define REGEN_LEARN_CMD   300                          // [cmd] min. driving torque request for sign detection
  #define REGEN_LEARN_RPM   150                          // [rpm] min. speed for sign detection
  #define REGEN_LEARN_I     100                          // [A*100] min. |current| counted as evidence (1 A)
  #define REGEN_LEARN_CNT   100                          // [loops] net evidence needed (100 * 5 ms = 0.5 s)
#endif

#if defined(SIDEBOARD_SERIAL_USART2)
extern SerialSideboard Sideboard_L;
#endif
#if defined(SIDEBOARD_SERIAL_USART3)
extern SerialSideboard Sideboard_R;
#endif
#if (defined(CONTROL_PPM_LEFT) && defined(DEBUG_SERIAL_USART3)) || (defined(CONTROL_PPM_RIGHT) && defined(DEBUG_SERIAL_USART2))
extern volatile uint16_t ppm_captured_value[PPM_NUM_CHANNELS+1];
#endif
#if (defined(CONTROL_PWM_LEFT) && defined(DEBUG_SERIAL_USART3)) || (defined(CONTROL_PWM_RIGHT) && defined(DEBUG_SERIAL_USART2))
extern volatile uint16_t pwm_captured_ch1_value;
extern volatile uint16_t pwm_captured_ch2_value;
#endif


//------------------------------------------------------------------------
// Global variables set here in main.c
//------------------------------------------------------------------------
uint8_t backwardDrive;
extern volatile uint32_t buzzerTimer;
volatile uint32_t main_loop_counter;
int16_t batVoltageCalib;         // global variable for calibrated battery voltage
int16_t board_temp_deg_c;        // global variable for calibrated temperature in degrees Celsius
int16_t left_dc_curr;            // global variable for Left DC Link current 
int16_t right_dc_curr;           // global variable for Right DC Link current
int16_t dc_curr;                 // global variable for Total DC Link current 
uint8_t brakePendulumLock;       // 1 = electric brake pendulum detected (wheel swinging on the stand), brake paused
uint8_t klVlimActive;            // 1 = KartLink speed limit active (limit below N_MOT_MAX)
int16_t cmdL;                    // global variable for Left Command
int16_t cmdR;                    // global variable for Right Command 

#ifdef ENABLE_ODOMETRY
extern int16_t odom_l;
extern int16_t odom_r;
#endif

//------------------------------------------------------------------------
// Local variables
//------------------------------------------------------------------------
#if defined(FEEDBACK_SERIAL_USART2) || defined(FEEDBACK_SERIAL_USART3)
typedef struct{
  uint16_t  start;
  int16_t   cmd1;
  int16_t   cmd2;
  int16_t   speedR_meas;
  int16_t   speedL_meas;
#ifdef ENABLE_ODOMETRY
  int16_t   wheelR_cnt;
  int16_t   wheelL_cnt;
#endif
  int16_t   batVoltage;
  int16_t   boardTemp;
  uint16_t  cmdLed;
  uint16_t  checksum;
} SerialFeedback;
#ifndef KARTLINK_ENABLE
static SerialFeedback Feedback;
#endif
#endif
#if defined(FEEDBACK_SERIAL_USART2)
static uint8_t sideboard_leds_L;
#endif
#if defined(FEEDBACK_SERIAL_USART3)
static uint8_t sideboard_leds_R;
#endif

#ifdef VARIANT_TRANSPOTTER
  uint8_t  nunchuk_connected;
  extern float    setDistance;  

  static uint8_t  checkRemote = 0;
  static uint16_t distance;
  static float    steering;
  static int      distanceErr;  
  static int      lastDistance = 0;
  static uint16_t transpotter_counter = 0;
#endif

static int16_t    speed;                // local variable for speed. -1000 to 1000
#ifndef VARIANT_TRANSPOTTER
  static int16_t  steer;                // local variable for steering. -1000 to 1000
  static int16_t  steerRateFixdt;       // local fixed-point variable for steering rate limiter
  static int16_t  speedRateFixdt;       // local fixed-point variable for speed rate limiter
  static int32_t  steerFixdt;           // local fixed-point variable for steering low-pass filter
  static int32_t  speedFixdt;           // local fixed-point variable for speed low-pass filter
#endif

static uint32_t    buzzerTimer_prev = 0;
static uint32_t    inactivity_timeout_counter;
static MultipleTap MultipleTapBrake;    // define multiple tap functionality for the Brake pedal

static uint16_t rate = RATE; // Adjustable rate to support multiple drive modes on startup

#ifdef MULTI_MODE_DRIVE
  static uint8_t drive_mode;
  static uint16_t max_speed;
#endif


int main(void) {

  HAL_Init();
  __HAL_RCC_AFIO_CLK_ENABLE();
  HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
  /* System interrupt init*/
  /* MemoryManagement_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(MemoryManagement_IRQn, 0, 0);
  /* BusFault_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(BusFault_IRQn, 0, 0);
  /* UsageFault_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(UsageFault_IRQn, 0, 0);
  /* SVCall_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(SVCall_IRQn, 0, 0);
  /* DebugMonitor_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DebugMonitor_IRQn, 0, 0);
  /* PendSV_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(PendSV_IRQn, 0, 0);
  /* SysTick_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);

  SystemClock_Config();

  HAL_Delay(STARTUP_DELAY_MS); // Wait to prevent spurious power-on when MCU is briefly back-powered (e.g. via UART). If the supply disappears, the MCU will simply lose power and not latch on.

  __HAL_RCC_DMA1_CLK_DISABLE();
  MX_GPIO_Init();
  MX_TIM_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  BLDC_Init();        // BLDC Controller Init

  HAL_GPIO_WritePin(OFF_PORT, OFF_PIN, GPIO_PIN_SET);   // Activate Latch
  Input_Lim_Init();   // Input Limitations Init
  Input_Init();       // Input Init

  HAL_ADC_Start(&hadc1);
  HAL_ADC_Start(&hadc2);

  poweronMelody();
  HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
  
  int32_t board_temp_adcFixdt = adc_buffer.temp << 16;  // Fixed-point filter output initialized with current ADC converted to fixed-point
  int16_t board_temp_adcFilt  = adc_buffer.temp;

  #ifdef MULTI_MODE_DRIVE
    if (adc_buffer.l_tx2 > input1[0].min + 50 && adc_buffer.l_rx2 > input2[0].min + 50) {
      drive_mode = 2;
      max_speed = MULTI_MODE_DRIVE_M3_MAX;
      rate = MULTI_MODE_DRIVE_M3_RATE;
      rtP_Left.n_max = rtP_Right.n_max = MULTI_MODE_M3_N_MOT_MAX << 4;
      rtP_Left.i_max = rtP_Right.i_max = (MULTI_MODE_M3_I_MOT_MAX * A2BIT_CONV) << 4;
    } else if (adc_buffer.l_tx2 > input1[0].min + 50) {
      drive_mode = 1;
      max_speed = MULTI_MODE_DRIVE_M2_MAX;
      rate = MULTI_MODE_DRIVE_M2_RATE;
      rtP_Left.n_max = rtP_Right.n_max = MULTI_MODE_M2_N_MOT_MAX << 4;
      rtP_Left.i_max = rtP_Right.i_max = (MULTI_MODE_M2_I_MOT_MAX * A2BIT_CONV) << 4;
    } else {
      drive_mode = 0;
      max_speed = MULTI_MODE_DRIVE_M1_MAX;
      rate = MULTI_MODE_DRIVE_M1_RATE;
      rtP_Left.n_max = rtP_Right.n_max = MULTI_MODE_M1_N_MOT_MAX << 4;
      rtP_Left.i_max = rtP_Right.i_max = (MULTI_MODE_M1_I_MOT_MAX * A2BIT_CONV) << 4;
    }

    printf("Drive mode %i selected: max_speed:%i acc_rate:%i \r\n", drive_mode, max_speed, rate);
  #endif

  // Loop until button is released
  while(HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN)) { HAL_Delay(10); }

  #ifdef MULTI_MODE_DRIVE
    // Wait until triggers are released. Exit if timeout elapses (to unblock if the inputs are not calibrated)
    int iTimeout = 0;
    while((adc_buffer.l_rx2 + adc_buffer.l_tx2) >= (input1[0].min + input2[0].min) && iTimeout++ < 300) {
      HAL_Delay(10);
    }
  #endif

  while(1) {
    if (buzzerTimer - buzzerTimer_prev > 16*DELAY_IN_MAIN_LOOP) {   // 1 ms = 16 ticks buzzerTimer

    readCommand();                        // Read Command: input1[inIdx].cmd, input2[inIdx].cmd
    calcAvgSpeed();                       // Calculate average measured speed: speedAvg, speedAvgAbs

    #ifndef VARIANT_TRANSPOTTER
      // ####### MOTOR ENABLING: Only if the initial input is very small (for SAFETY) #######
      if (enable == 0 && !rtY_Left.z_errCode && !rtY_Right.z_errCode && 
          ABS(input1[inIdx].cmd) < 50 && ABS(input2[inIdx].cmd) < 50){
        beepShort(6);                     // make 2 beeps indicating the motor enable
        beepShort(4); HAL_Delay(100);
        steerFixdt = speedFixdt = 0;      // reset filters
        enable = 1;                       // enable motors
        #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("-- Motors enabled --\r\n");
        #endif
      }

      // ####### VARIANT_HOVERCAR #######
      #if defined(VARIANT_HOVERCAR) || defined(VARIANT_SKATEBOARD) || defined(ELECTRIC_BRAKE_ENABLE)
        uint16_t speedBlend;                                        // Calculate speed Blend, a number between [0, 1] in fixdt(0,16,15)
        speedBlend = (uint16_t)(((CLAMP(speedAvgAbs,10,60) - 10) << 15) / 50); // speedBlend [0,1] is within [10 rpm, 60rpm]
      #endif

      #ifdef STANDSTILL_HOLD_ENABLE
        standstillHold();                                           // Apply Standstill Hold functionality. Only available and makes sense for VOLTAGE or TORQUE Mode
      #endif

      #ifdef VARIANT_HOVERCAR
      if (inIdx == CONTROL_ADC) {                                   // Only use use implementation below if pedals are in use (ADC input)
        if (speedAvgAbs < 60) {                                     // Check if Hovercar is physically close to standstill to enable Double tap detection on Brake pedal for Reverse functionality
          multipleTapDet(input1[inIdx].cmd, HAL_GetTick(), &MultipleTapBrake); // Brake pedal in this case is "input1" variable
        }

        if (input1[inIdx].cmd > 30) {                               // If Brake pedal (input1) is pressed, bring to 0 also the Throttle pedal (input2) to avoid "Double pedal" driving
          input2[inIdx].cmd = (int16_t)((input2[inIdx].cmd * speedBlend) >> 15);
          cruiseControl((uint8_t)rtP_Left.b_cruiseCtrlEna);         // Cruise control deactivated by Brake pedal if it was active
        }
      }
      #endif

      #ifdef ELECTRIC_BRAKE_ENABLE
        int16_t cmdDrv = input2[inIdx].cmd;                         // Driver request BEFORE the brake mapping (used by the standstill fix below)
        electricBrake(speedBlend, MultipleTapBrake.b_multipleTap);  // Apply Electric Brake. Only available and makes sense for TORQUE Mode
      #endif

      #ifdef VARIANT_HOVERCAR
      if (inIdx == CONTROL_ADC) {                                   // Only use use implementation below if pedals are in use (ADC input)
        if (speedAvg > 0) {                                         // Make sure the Brake pedal is opposite to the direction of motion AND it goes to 0 as we reach standstill (to avoid Reverse driving by Brake pedal) 
          input1[inIdx].cmd = (int16_t)((-input1[inIdx].cmd * speedBlend) >> 15);
        } else {
          input1[inIdx].cmd = (int16_t)(( input1[inIdx].cmd * speedBlend) >> 15);
        }
      }
      #endif

      #ifdef VARIANT_SKATEBOARD
        if (input2[inIdx].cmd < 0) {                                // When Throttle is negative, it acts as brake. This condition is to make sure it goes to 0 as we reach standstill (to avoid Reverse driving) 
          if (speedAvg > 0) {                                       // Make sure the braking is opposite to the direction of motion
            input2[inIdx].cmd  = (int16_t)(( input2[inIdx].cmd * speedBlend) >> 15);
          } else {
            input2[inIdx].cmd  = (int16_t)((-input2[inIdx].cmd * speedBlend) >> 15);
          }
        }
      #endif

      // ####### LOW-PASS FILTER #######
      rateLimiter16(input1[inIdx].cmd, rate, &steerRateFixdt);
      rateLimiter16(input2[inIdx].cmd, rate, &speedRateFixdt);
      filtLowPass32(steerRateFixdt >> 4, FILTER, &steerFixdt);
      filtLowPass32(speedRateFixdt >> 4, FILTER, &speedFixdt);
      steer = (int16_t)(steerFixdt >> 16);  // convert fixed-point to integer
      speed = (int16_t)(speedFixdt >> 16);  // convert fixed-point to integer

      // ####### VARIANT_HOVERCAR #######
      #ifdef VARIANT_HOVERCAR
      if (inIdx == CONTROL_ADC) {               // Only use use implementation below if pedals are in use (ADC input)

        #ifdef MULTI_MODE_DRIVE
        if (speed >= max_speed) {
          speed = max_speed;
        }
        #endif

        if (!MultipleTapBrake.b_multipleTap) {  // Check driving direction
          speed = steer + speed;                // Forward driving: in this case steer = Brake, speed = Throttle
        } else {
          speed = steer - speed;                // Reverse driving: in this case steer = Brake, speed = Throttle
        }
        steer = 0;                              // Do not apply steering to avoid side effects if STEER_COEFFICIENT is NOT 0
      }
      #endif

      // ####### ELECTRIC BRAKE: NO FILTER LAG NEAR STANDSTILL #######
      // The brake is mapped before the rate limiter / low-pass, so near standstill the filtered brake torque lags behind
      // speedBlend. A light wheel (on the stand) is then braked past zero and driven backwards -> forward/backward pendulum.
      // Fix: in the brake zone below 60 rpm the filtered brake may not exceed the brake for the CURRENT speed, below 10 rpm 0.
      // Throttle, reverse stick and braking above 60 rpm are unchanged.
      #if defined(ELECTRIC_BRAKE_ENABLE) && (CTRL_TYP_SEL == FOC_CTRL) && (CTRL_MOD_REQ == TRQ_MODE)
        if (cmdDrv >= -ELECTRIC_BRAKE_THRES && cmdDrv < ELECTRIC_BRAKE_THRES && speedAvgAbs < 60) {
          if (speedAvgAbs < 10) {
            speed = 0;
          } else if ((speedAvg > 0 && speed < 0) || (speedAvg < 0 && speed > 0)) {
            int16_t brakeMag = (int16_t)((((ELECTRIC_BRAKE_MAX * (int32_t)speedBlend) >> 15) * (ELECTRIC_BRAKE_THRES - ABS(cmdDrv))) / ELECTRIC_BRAKE_THRES);
            speed = CLAMP(speed, -brakeMag, brakeMag);
          }
        }

        // ####### ELECTRIC BRAKE: PENDULUM DETECTION #######
        // n_mot is the mean of the last 4 hall periods and is held up to 125 ms, so at low speed it lags ~100 ms.
        // A light wheel (on the stand) can then still swing. Detection: 2 direction changes (|speed| >= 15 rpm)
        // in the brake zone, each within 1 s of the previous one -> no brake torque below 60 rpm until the wheel
        // stands still for 0.5 s, exceeds 60 rpm or the driver leaves the brake zone. On the ground a brake never
        // reverses the kart, so this does not trigger there.
        {
          static int8_t   pendLastDir  = 0;
          static uint8_t  pendRevCnt   = 0;
          static uint16_t pendRevTimer = 0;
          static uint16_t pendRelCnt   = 0;
          static uint8_t  pendLock     = 0;
          uint8_t brakeZone = (cmdDrv >= -ELECTRIC_BRAKE_THRES && cmdDrv < ELECTRIC_BRAKE_THRES);

          if (brakeZone) {
            int8_t dir = (speedAvg >= 15) ? 1 : ((speedAvg <= -15) ? -1 : 0);
            if (dir != 0) {
              if (pendLastDir != 0 && dir != pendLastDir) {         // direction change
                pendRevCnt++;
                pendRevTimer = 200;                                 // 1 s window for the next one
              }
              pendLastDir = dir;
            }
            if (pendRevTimer > 0) { pendRevTimer--; } else { pendRevCnt = 0; }
            if (pendRevCnt >= 2)  { pendLock = 1; }
          } else {
            pendLastDir = 0; pendRevCnt = 0; pendRevTimer = 0; pendLock = 0; pendRelCnt = 0;
          }

          if (pendLock) {
            if (speedAvgAbs >= 60) {                                // real speed again -> normal brake
              pendLock = 0; pendRevCnt = 0; pendRelCnt = 0;
            } else if (speedAvgAbs < 5) {
              if (++pendRelCnt >= 100) { pendLock = 0; pendRevCnt = 0; pendRelCnt = 0; }   // 0.5 s standstill
            } else {
              pendRelCnt = 0;
            }
          }
          brakePendulumLock = pendLock;
          if (pendLock && brakeZone) {
            speed = 0;                                              // let the wheel coast out
          }

          // No push after a direction change: once the wheel has changed its direction while in the brake zone,
          // the brake may only brake (or let it roll), never drive the wheel in its new direction. A swinging wheel
          // then gets no more energy and settles; a kart rolling back on a slope is never pushed downhill by
          // leftover brake torque. Reset when the driver leaves the brake zone (throttle / reverse).
          static int8_t  pendRefDir   = 0;
          static uint8_t pendReversed = 0;
          uint8_t        pushBlocked  = 0;
          if (brakeZone) {
            int8_t dirNow = (speedAvg >= 15) ? 1 : ((speedAvg <= -15) ? -1 : 0);
            if (dirNow != 0) {
              if (pendRefDir == 0) {
                pendRefDir = dirNow;
              } else if (dirNow != pendRefDir) {
                pendReversed = 1;
                pendRefDir   = dirNow;
              }
            }
            if (pendReversed && ((speedAvg > 0 && speed > 0) || (speedAvg < 0 && speed < 0))) {
              pushBlocked = (speed != 0);
              speed = 0;                                            // would drive the wheel -> not allowed
            }
          } else {
            pendRefDir = 0; pendReversed = 0;
          }

          // Soft brake return: in the brake zone the brake torque may rise at most as fast as the input filter
          // allows (RATE). After one of the protections above has intervened it rises only with
          // ELECTRIC_BRAKE_SOFT_RATE, so the brake comes back gently instead of hitting the wheel. Reducing the
          // brake is always immediate. Back to normal when the driver leaves the brake zone.
          static int16_t ebOutMag  = 0;
          static uint8_t ebRecover = 0;
          if (brakeZone) {
            if (pendLock || pushBlocked) {
              ebRecover = 1;
            }
            if ((speedAvg > 0 && speed < 0) || (speedAvg < 0 && speed > 0)) {
              int16_t allowed = ebOutMag + (ebRecover ? ELECTRIC_BRAKE_SOFT_RATE : (RATE >> 4));
              speed    = CLAMP(speed, -allowed, allowed);
              ebOutMag = ABS(speed);
            } else {
              ebOutMag = 0;
            }
          } else {
            ebRecover = 0; ebOutMag = 0;
          }
        }
      #endif

      // ####### KARTLINK: SPEED LIMIT + EMERGENCY STOP #######
      #ifdef KARTLINK_ENABLE
        kl_tick();                                                  // watchdog: gap detection, latch, release

        // Speed limit from the ESP. NOT through the controller's n_max: that brakes inside the motor interrupt and
        // would bypass the regen limiter below (downhill with a full battery -> overcharge / BMS cut-off).
        // Instead a limiter on the torque command here, BEFORE the regen limiter:
        //  - drive torque in the direction of motion is capped by a PI controller on the measured speed
        //    (P: full torque KL_VLIM_FULL_BELOW rpm below the limit, I: removes the droop uphill), with a short lead
        //    on the acceleration against overshoot;
        //  - faster than limit + KL_VLIM_BRAKE_START (e.g. downhill, also while coasting): brake against the motion,
        //    rising gently. This brake goes through the regen limiter and the dissipative brake like any other
        //    brake -> the battery is always protected; if it cannot take more, the kart may get faster than the limit.
        //  - a stronger brake of the driver always wins; a lower limit is approached gently (KL_VLIM_DROP).
        //  - the P gain is scaled by the measured "acceleration per torque": a wheel in the air (stand) accelerates
        //    ~70x faster than the kart and would oscillate with the kart gains (knocking brake pulses on the stand);
        //  - the over-speed brake only engages if the kart does NOT slow down by itself with the drive torque cut
        //    (downhill); a short overshoot on the flat just coasts off. Brake in and out are ramped.
        {
          static int32_t nLimFix   = (int32_t)N_MOT_MAX << 4;     // effective limit [rpm<<4]
          static int32_t vlI       = 1000 << 8;                     // integrator, drive torque cap [cmd<<8]
          static int32_t vlCap     = 1000;                          // applied drive torque cap [cmd] (rises slowly)
          static int32_t vlBrake   = 0;                             // limiter brake [cmd]
          static int32_t vlBI      = 0;                             // brake integrator, holds the slope [cmd<<8]
          static uint8_t vlBrakeOn = 0;                             // over-speed brake engaged
          static uint8_t vlBrkCnt  = 0;                             // engage / release timers [5 ms]
          static uint8_t vlRelCnt  = 0;
          static int32_t vlNF      = 0;                             // filtered speed [rpm<<4], tau ~20 ms
          static int32_t vlRing[KL_VLIM_ACC_N];                     // vlNF history for the acceleration
          static uint8_t vlRi      = 0;
          static int32_t vlAcc     = 0;                             // acceleration over KL_VLIM_ACC_N*5 ms [rpm/s]
          static int32_t vlUF      = 0;                             // filtered drive torque along the motion [cmd]
          static int32_t vlGain    = KL_VLIM_G_REF;                 // measured [rpm/s per 1000 cmd]
          static uint8_t vlInit    = 0;

          if (!vlInit) {
            vlNF = (int32_t)speedAvgAbs << 4;
            for (uint8_t i = 0; i < KL_VLIM_ACC_N; i++) { vlRing[i] = vlNF; }
            vlInit = 1;
          }
          vlNF  += (((int32_t)speedAvgAbs << 4) - vlNF) >> 2;
          int32_t accRaw = ((vlNF - vlRing[vlRi]) * (1000 / (5 * KL_VLIM_ACC_N))) >> 4;
          vlRing[vlRi] = vlNF;
          vlRi = (vlRi + 1 < KL_VLIM_ACC_N) ? (vlRi + 1) : 0;
          vlAcc += (accRaw - vlAcc) >> 2;
          int32_t nF = vlNF >> 4;
          int8_t  dir = (speedAvgAbs >= 10) ? ((speedAvg > 0) ? 1 : -1) : ((speed > 0) ? 1 : ((speed < 0) ? -1 : 0));

          // plant gain while clearly driving (learned all the time, also before the limit is reached)
          if (vlUF >= 200 && vlAcc > 0) {
            vlGain += ((vlAcc * 1000) / vlUF - vlGain) >> 4;
          }
          vlGain = MAX(vlGain, 1);

          uint16_t vl  = kl_vlimRpm();
          int32_t  tgt = vl ? ((int32_t)CLAMP(vl, 20, N_MOT_MAX) << 4) : ((int32_t)N_MOT_MAX << 4);
          if (tgt >= nLimFix) {
            nLimFix = tgt;                                          // higher limit / off: immediately
          } else {
            int32_t from = MIN(nLimFix, MAX(tgt, (int32_t)speedAvgAbs << 4));   // never above the current speed
            nLimFix = MAX(tgt, from - KL_VLIM_DROP);
          }
          klVlimActive = (nLimFix < ((int32_t)N_MOT_MAX << 4));

          if (klVlimActive && !kl_estopActive()) {
            int32_t nLim = nLimFix >> 4;
            int32_t sc   = CLAMP((KL_VLIM_G_REF * 256) / vlGain, 8, 256);                // 256 = kart, smaller = lighter / in the air

            // drive torque cap: PI on the predicted speed, P scaled by the plant gain
            int32_t pred = nF + ((MAX(vlAcc, 0) * KL_VLIM_LEAD_MS) / 1000);
            int32_t err  = nLim - pred;                                                 // [rpm] > 0: below the limit
            vlI += (KL_VLIM_KI * err * 256) / 200;
            vlI  = CLAMP(vlI, 0, 1000 << 8);
            int32_t capRaw = CLAMP((vlI >> 8) + (err * 1000 * sc) / (KL_VLIM_FULL_BELOW * 256), 0, 1000);
            if (nF > nLim || err < -KL_VLIM_PRED_DECAY) { vlI -= vlI >> 4; }            // over / overshoot predicted: I down fast (tau ~80 ms)
            vlCap = (capRaw <= vlCap) ? capRaw : MIN(capRaw, vlCap + KL_VLIM_CAP_RISE);  // down at once, up gently

            // over-speed brake: only if the speed does not drop by itself (downhill), after KL_VLIM_BRAKE_DELAY.
            // P above limit + KL_VLIM_BRAKE_START, I towards limit + KL_VLIM_BRAKE_START/2 (holds the slope).
            int32_t over = nF - nLim;                                                     // [rpm]
            int32_t want = 0;
            if (!vlBrakeOn) {
              vlBrkCnt = (over > KL_VLIM_BRAKE_START && vlAcc > -KL_VLIM_COAST_DEC) ? (uint8_t)MIN(vlBrkCnt + 1, 255) : 0;
              if (vlBrkCnt >= KL_VLIM_BRAKE_DELAY) { vlBrakeOn = 1;  vlRelCnt = 0; }
            }
            if (vlBrakeOn) {
              vlBI += (KL_VLIM_KBI * (over - KL_VLIM_BRAKE_START / 2) * 256) / 200;
              vlBI  = CLAMP(vlBI, 0, KL_VLIM_BRAKE_MAX << 8);
              want  = CLAMP(MAX(over - KL_VLIM_BRAKE_START, 0) * KL_VLIM_KB + (vlBI >> 8), 0, KL_VLIM_BRAKE_MAX);
              vlRelCnt = (want == 0) ? (uint8_t)MIN(vlRelCnt + 1, 255) : 0;
              if (vlRelCnt >= KL_VLIM_BRAKE_REL) { vlBrakeOn = 0;  vlBI = 0;  vlBrkCnt = 0; }
              vlCap = 0;  vlI = 0;                                                         // no drive while the limiter brakes
            }
            vlBrake = (want > vlBrake) ? MIN(want, vlBrake + KL_VLIM_BRAKE_RATE)            // ramped in AND out: no torque steps
                                       : MAX(want, vlBrake - KL_VLIM_BRAKE_RATE);

            if (dir != 0) {
              int32_t along = (int32_t)speed * dir;                                        // > 0 drive, < 0 brake
              if (along > vlCap) { along = vlCap; }
              if (vlBrake > 0 && along > -vlBrake) { along = -vlBrake; }                   // the stronger brake wins
              speed = (int16_t)(along * dir);
            }
          } else {
            vlI = 1000 << 8;  vlCap = 1000;  vlBrake = 0;  vlBI = 0;  vlBrakeOn = 0;  vlBrkCnt = 0;  vlRelCnt = 0;
          }
          if (dir != 0) { vlUF += (MAX((int32_t)speed * dir, 0) - vlUF) >> 4; }          // applied drive torque, for vlGain
        }

        // Emergency stop: full brake against the motion, ramped in over KL_ESTOP_RAMP, faded out 60 -> 10 rpm,
        // no steering. Placed before the regen limiter, so the battery / BMS stay protected.
        // Anti-pendulum (see KL_ESTOP_LEAD_MS): the brake direction is fixed when the E-stop starts and the brake ends
        // for good near standstill. It never drives the wheel the other way. Re-armed only if the kart speeds up by
        // itself with 0 torque (rolling downhill), then against that direction.
        {
          static int16_t estopMag   = 0;
          static int8_t  estopDir   = 0;                      // direction of motion braked against, 0 = brake finished
          static uint8_t estopOn    = 0;                      // E-stop seen in the previous loop
          static int16_t estopRing[KL_ESTOP_ACC_N];
          static uint8_t estopRi    = 0;
          static int16_t estopLast  = 0;
          static uint8_t estopRearm = 0;
          if (kl_estopActive()) {
            if (!estopOn) {                                   // E-stop just latched
              estopOn = 1;  estopMag = 0;  estopRi = 0;  estopRearm = 0;  estopLast = speedAvgAbs;
              for (uint8_t i = 0; i < KL_ESTOP_ACC_N; i++) { estopRing[i] = speedAvg; }
              estopDir = (speedAvg >= 10) ? 1 : ((speedAvg <= -10) ? -1 : 0);
            }
            int16_t old = estopRing[estopRi];
            estopRing[estopRi] = speedAvg;
            estopRi = (uint8_t)((estopRi + 1) % KL_ESTOP_ACC_N);
            int32_t acc = (int32_t)(speedAvg - old) * (1000 / (5 * KL_ESTOP_ACC_N));        // [rpm/s]

            if (estopDir != 0) {
              int32_t along = (int32_t)speedAvg * estopDir;
              int32_t pred  = along + (acc * estopDir * KL_ESTOP_LEAD_MS) / 1000;
              if (along < 10 || (along < 60 && pred < 10)) {   // standstill reached (or will be within the lag)
                estopDir = 0;  estopMag = 0;  estopRearm = 0;  estopLast = speedAvgAbs;
              }
            } else {
              if (speedAvgAbs >= KL_ESTOP_REARM_RPM && speedAvgAbs > estopLast) {
                if (estopRearm < 255) { estopRearm++; }
              } else if (speedAvgAbs < estopLast || speedAvgAbs < KL_ESTOP_REARM_RPM) {
                estopRearm = 0;
              }
              estopLast = speedAvgAbs;
              if (estopRearm >= KL_ESTOP_REARM_MS / 5) { estopDir = (speedAvg > 0) ? 1 : -1;  estopRearm = 0; }
            }

            if (estopDir != 0) {
              estopMag = MIN(estopMag + KL_ESTOP_RAMP, KL_ESTOP_BRAKE);
              speed = (int16_t)(-estopDir * (((int32_t)estopMag * speedBlend) >> 15));
            } else {
              speed = 0;
            }
            steer = 0;
            speedRateFixdt = (int16_t)(speed << 4);  speedFixdt = (int32_t)speed << 16;   // filters follow -> no jump on release
            steerRateFixdt = 0;                       steerFixdt = 0;
          } else {
            estopMag = 0;  estopOn = 0;  estopDir = 0;
          }
        }
      #endif

      // ####### REGEN LIMIT: CHARGE CURRENT (CC) + BATTERY VOLTAGE (CV) #######
      // Acts only on braking commands (speed opposite to the direction of motion), after the input filters.
      // The brake limit is changed smoothly by an integrator, it is never switched on/off.
      // Driving commands, standstill and I_DC_MAX are untouched.
      #ifdef REGEN_ACTIVE
      {
        int32_t iRaw   = ((curDC_sumFilt >> 6) * 100) / A2BIT_CONV;                            // [A*100] measured, sign unknown
        uint8_t braking  = (speedAvg > 0 && speed < 0) || (speedAvg < 0 && speed > 0);
        uint8_t motoring = (speedAvg > 0 && speed > 0) || (speedAvg < 0 && speed < 0);

        // Automatic sign detection: driving with clear torque in the direction of motion ALWAYS draws
        // current from the battery (P = T * w > 0). Whatever sign the shunt shows then is "discharge".
        if (!regenSignLearned && motoring && ABS(speed) >= REGEN_LEARN_CMD && speedAvgAbs >= REGEN_LEARN_RPM) {
          if      (iRaw >  REGEN_LEARN_I) { regenSignCnt++; }
          else if (iRaw < -REGEN_LEARN_I) { regenSignCnt--; }
          if (regenSignCnt >=  REGEN_LEARN_CNT) { regenDcSign =  1; regenSignLearned = 1; }
          if (regenSignCnt <= -REGEN_LEARN_CNT) { regenDcSign = -1; regenSignLearned = 1; }
        }

        int32_t iBat   = regenDcSign * iRaw;                                                   // [A*100] + discharge / - charge
        int32_t iChg   = -iBat;                                                                // [A*100] net charge current (negative = discharge)
        int32_t iRegen = MAX(iChg, 0);                                                         // [A*100] charge current
        regenCurr      = (int16_t)iRegen;
        regenBatCurr   = (int16_t)CLAMP(iBat, -32000, 32000);

        // Fast battery voltage at the board [V*100]. It rises while braking because of the battery's internal resistance
        int32_t vBat   = ((batFastFilt >> 3) * BAT_CALIB_REAL_VOLTAGE) / (BAT_CALIB_ADC * 64);
        regenVolt      = (int16_t)vBat;

        int32_t brakeReq = braking ? ABS(speed) : 0;

        // Live curve: allowed net charge current over battery voltage [A*100]
        int32_t iLim   = ((int32_t)REGEN_I_MAX * 100 * CLAMP(REGEN_V_MAX - vBat, 0, REGEN_V_MAX - REGEN_V_DERATE)) / (REGEN_V_MAX - REGEN_V_DERATE);

        // Voltage ceiling: REGEN_V_MAX, or with a full battery its rest voltage + 0.1 V (net 0 A is allowed), never above REGEN_V_ABS.
        // Without this a full battery (rest voltage > REGEN_V_MAX) would force a net discharge and the brake would be gone completely.
        if (!braking) { regenVRest = vBat; }
        int32_t vCap   = CLAMP(regenVRest + 10, REGEN_V_MAX, REGEN_V_ABS);

        if (braking && iRegen < (iLim - REGEN_TRACK_I) && vBat < (REGEN_V_DERATE - REGEN_TRACK_V)) {
          regenLimFixdt  = (brakeReq + REGEN_LIM_MARGIN) << 4;                                // far from both limits: brake follows the request freely
        } else if (braking) {
          int32_t termI  = ((iLim - iChg) * REGEN_KI) / 100;                                   // current loop on the curve (signed: a discharge from the d-current makes room)  [cmd/16]
          int32_t termV  = ((vCap - vBat) * REGEN_KV) / 100;                                   // voltage loop  [cmd/16]
          regenLimFixdt += MIN(termI, termV);                                                  // the more restrictive one wins
        } else {
          regenLimFixdt  = (REGEN_LIM_MARGIN << 4);                                           // not braking: ready for the next brake
        }
        regenLimFixdt = CLAMP(regenLimFixdt, 0, MIN(brakeReq + REGEN_LIM_MARGIN, 1000) << 4);  // anti-windup

        uint8_t limiting = braking && (brakeReq > (regenLimFixdt >> 4) + 5);                   // the limit really cuts the requested brake
        regenLimiting = limiting;
        if (braking) {
          int16_t brakeLim = (int16_t)(regenLimFixdt >> 4);
          speed = CLAMP(speed, -brakeLim, brakeLim);
        }

        // ####### DISSIPATIVE BRAKING: d-current while the regen limit cuts the brake #######
        #ifdef REGEN_DISSIPATE_ENABLE
        {
          if      (limiting) { dissIdFix += DISS_RAMP_UP; }                                    // brake is cut -> burn more
          else if (braking)  { dissIdFix -= DISS_RAMP_UP; }                                    // enough brake -> burn less
          else               { dissIdFix -= DISS_RAMP_DN; }                                    // not braking -> off quickly

          // I2t: REGEN_DISS_ID_MAX for about REGEN_DISS_HEAT_TIME, then down to REGEN_DISS_ID_CONT (recovers below it)
          int32_t idA10  = dissIdFix / (DISS_ID_UNIT / 10);                                    // [A*10]
          dissHeat       = CLAMP(dissHeat + idA10 * idA10 - REGEN_DISS_ID_CONT * REGEN_DISS_ID_CONT * 100, 0, DISS_HEAT_BUDGET);
          int32_t frac   = (DISS_HEAT_BUDGET - dissHeat) / (DISS_HEAT_BUDGET >> 8);            // 256 = full budget left
          int32_t idMax  = REGEN_DISS_ID_CONT * DISS_ID_UNIT + (((REGEN_DISS_ID_MAX - REGEN_DISS_ID_CONT) * DISS_ID_UNIT * frac) >> 8);
          dissIdFix      = CLAMP(dissIdFix, 0, idMax);
          regenDissId    = (int16_t)(dissIdFix / (DISS_ID_UNIT / 10));

          // Feed the d-current through the field weakening path of the controller: input factor forced to 1,
          // speed factor = fade-in REGEN_DISS_RPM_LO..HI (each motor by its own speed, 0 A below LO and at standstill).
          // Magnitude = dissIdFix.
          if (dissIdFix > 0) {
            if (!dissOn) {
              dissSave[0] = rtP_Left.r_fieldWeakLo;     dissSave[1] = rtP_Left.r_fieldWeakHi;
              dissSave[2] = rtP_Left.n_fieldWeakAuthLo; dissSave[3] = rtP_Left.n_fieldWeakAuthHi;
              dissSave[4] = rtP_Left.id_fieldWeakMax;
              __disable_irq();
              rtP_Left.r_fieldWeakLo     = rtP_Right.r_fieldWeakLo     = -1;
              rtP_Left.r_fieldWeakHi     = rtP_Right.r_fieldWeakHi     = 0;
              rtP_Left.n_fieldWeakAuthLo = rtP_Right.n_fieldWeakAuthLo = REGEN_DISS_RPM_LO << 4;
              rtP_Left.n_fieldWeakAuthHi = rtP_Right.n_fieldWeakAuthHi = REGEN_DISS_RPM_HI << 4;
              rtP_Left.id_fieldWeakMax   = rtP_Right.id_fieldWeakMax   = (int16_t)dissIdFix;
              __enable_irq();
              dissOn = 1;
            }
            rtP_Left.id_fieldWeakMax = rtP_Right.id_fieldWeakMax = (int16_t)dissIdFix;
          } else if (dissOn) {                                                                 // back to normal field weakening
            __disable_irq();
            rtP_Left.r_fieldWeakHi     = rtP_Right.r_fieldWeakHi     = dissSave[1];
            rtP_Left.r_fieldWeakLo     = rtP_Right.r_fieldWeakLo     = dissSave[0];
            rtP_Left.n_fieldWeakAuthHi = rtP_Right.n_fieldWeakAuthHi = dissSave[3];
            rtP_Left.n_fieldWeakAuthLo = rtP_Right.n_fieldWeakAuthLo = dissSave[2];
            rtP_Left.id_fieldWeakMax   = rtP_Right.id_fieldWeakMax   = dissSave[4];
            __enable_irq();
            dissOn = 0;
          }
        }
        #endif
      }
      #endif

      #if defined(TANK_STEERING) && !defined(VARIANT_HOVERCAR) && !defined(VARIANT_SKATEBOARD)
        // Tank steering (no mixing)
        cmdL = steer; 
        cmdR = speed;
      #else 
        // ####### MIXER #######
        mixerFcn(speed << 4, steer << 4, &cmdR, &cmdL);   // This function implements the equations above
      #endif


      // ####### SET OUTPUTS (if the target change is less than +/- 100) #######
      #ifdef INVERT_R_DIRECTION
        pwmr = cmdR;
      #else
        pwmr = -cmdR;
      #endif
      #ifdef INVERT_L_DIRECTION
        pwml = -cmdL;
      #else
        pwml = cmdL;
      #endif
    #endif

    #ifdef VARIANT_TRANSPOTTER
      distance    = CLAMP(input1[inIdx].cmd - 180, 0, 4095);
      steering    = (input2[inIdx].cmd - 2048) / 2048.0;
      distanceErr = distance - (int)(setDistance * 1345);

      if (nunchuk_connected == 0) {
        cmdL = cmdL * 0.8f + (CLAMP(distanceErr + (steering*((float)MAX(ABS(distanceErr), 50)) * ROT_P), -850, 850) * -0.2f);
        cmdR = cmdR * 0.8f + (CLAMP(distanceErr - (steering*((float)MAX(ABS(distanceErr), 50)) * ROT_P), -850, 850) * -0.2f);
        if (distanceErr > 0) {
          enable = 1;
        }
        if (distanceErr > -300) {
          #ifdef INVERT_R_DIRECTION
            pwmr = cmdR;
          #else
            pwmr = -cmdR;
          #endif
          #ifdef INVERT_L_DIRECTION
            pwml = -cmdL;
          #else
            pwml = cmdL;
          #endif

          if (checkRemote) {
            if (!HAL_GPIO_ReadPin(LED_PORT, LED_PIN)) {
              //enable = 1;
            } else {
              enable = 0;
            }
          }
        } else {
          enable = 0;
        }
        timeoutCntGen = 0;
        timeoutFlgGen = 0;
      }

      if (timeoutFlgGen) {
        pwml = 0;
        pwmr = 0;
        enable = 0;
        #ifdef SUPPORT_LCD
          LCD_SetLocation(&lcd,  0, 0); LCD_WriteString(&lcd, "Len:");
          LCD_SetLocation(&lcd,  8, 0); LCD_WriteString(&lcd, "m(");
          LCD_SetLocation(&lcd, 14, 0); LCD_WriteString(&lcd, "m)");
        #endif
        HAL_Delay(1000);
        nunchuk_connected = 0;
      }

      if ((distance / 1345.0) - setDistance > 0.5 && (lastDistance / 1345.0) - setDistance > 0.5) { // Error, robot too far away!
        enable = 0;
        beepLong(5);
        #ifdef SUPPORT_LCD
          LCD_ClearDisplay(&lcd);
          HAL_Delay(5);
          LCD_SetLocation(&lcd, 0, 0); LCD_WriteString(&lcd, "Emergency Off!");
          LCD_SetLocation(&lcd, 0, 1); LCD_WriteString(&lcd, "Keeper too fast.");
        #endif
        poweroff();
      }

      #ifdef SUPPORT_NUNCHUK
        if (transpotter_counter % 500 == 0) {
          if (nunchuk_connected == 0 && enable == 0) {
              if(Nunchuk_Read() == NUNCHUK_CONNECTED) {
                #ifdef SUPPORT_LCD
                  LCD_SetLocation(&lcd, 0, 0); LCD_WriteString(&lcd, "Nunchuk Control");
                #endif
                nunchuk_connected = 1;
	      }
	    } else {
              nunchuk_connected = 0;
	    }
          }
        }   
      #endif

      #ifdef SUPPORT_LCD
        if (transpotter_counter % 100 == 0) {
          if (LCDerrorFlag == 1 && enable == 0) {

          } else {
            if (nunchuk_connected == 0) {
              LCD_SetLocation(&lcd,  4, 0); LCD_WriteFloat(&lcd,distance/1345.0,2);
              LCD_SetLocation(&lcd, 10, 0); LCD_WriteFloat(&lcd,setDistance,2);
            }
            LCD_SetLocation(&lcd,  4, 1); LCD_WriteFloat(&lcd,batVoltage, 1);
            // LCD_SetLocation(&lcd, 11, 1); LCD_WriteFloat(&lcd,MAX(ABS(currentR), ABS(currentL)),2);
          }
        }
      #endif
      transpotter_counter++;
    #endif

    // ####### SIDEBOARDS HANDLING #######
    #if defined(SIDEBOARD_SERIAL_USART2)
      sideboardSensors((uint8_t)Sideboard_L.sensors);
    #endif
    #if defined(FEEDBACK_SERIAL_USART2)
      sideboardLeds(&sideboard_leds_L);
    #endif
    #if defined(SIDEBOARD_SERIAL_USART3)
      sideboardSensors((uint8_t)Sideboard_R.sensors);
    #endif
    #if defined(FEEDBACK_SERIAL_USART3)
      sideboardLeds(&sideboard_leds_R);
    #endif
    

    // ####### CALC BOARD TEMPERATURE #######
    filtLowPass32(adc_buffer.temp, TEMP_FILT_COEF, &board_temp_adcFixdt);
    board_temp_adcFilt  = (int16_t)(board_temp_adcFixdt >> 16);  // convert fixed-point to integer
    board_temp_deg_c    = (TEMP_CAL_HIGH_DEG_C - TEMP_CAL_LOW_DEG_C) * (board_temp_adcFilt - TEMP_CAL_LOW_ADC) / (TEMP_CAL_HIGH_ADC - TEMP_CAL_LOW_ADC) + TEMP_CAL_LOW_DEG_C;

    // ####### CALC CALIBRATED BATTERY VOLTAGE #######
    batVoltageCalib = batVoltage * BAT_CALIB_REAL_VOLTAGE / BAT_CALIB_ADC;

    // ####### CALC DC LINK CURRENT #######
    left_dc_curr  = -(rtU_Left.i_DCLink * 100) / A2BIT_CONV;   // Left DC Link Current * 100 
    right_dc_curr = -(rtU_Right.i_DCLink * 100) / A2BIT_CONV;  // Right DC Link Current * 100
    dc_curr       = left_dc_curr + right_dc_curr;            // Total DC Link Current * 100

    // ####### DEBUG SERIAL OUT #######
    #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
      if (main_loop_counter % 25 == 0) {    // Send data periodically every 125 ms      
        #if defined(DEBUG_SERIAL_PROTOCOL)
          process_debug();
        #else
          printf("in1:%i in2:%i cmdL:%i cmdR:%i BatADC:%i BatV:%i TempADC:%i Temp:%i \r\n",
            input1[inIdx].raw,        // 1: INPUT1
            input2[inIdx].raw,        // 2: INPUT2
            cmdL,                     // 3: output command: [-1000, 1000]
            cmdR,                     // 4: output command: [-1000, 1000]
            adc_buffer.batt1,         // 5: for battery voltage calibration
            batVoltageCalib,          // 6: for verifying battery voltage calibration
            board_temp_adcFilt,       // 7: for board temperature calibration
            board_temp_deg_c);        // 8: for verifying board temperature calibration
        #endif
      }
    #endif

    // ####### FEEDBACK SERIAL OUT #######
    #if defined(KARTLINK_ENABLE) && defined(FEEDBACK_SERIAL_USART3)
      if (main_loop_counter % 2 == 0 && __HAL_DMA_GET_COUNTER(huart3.hdmatx) == 0) {    // every 10 ms
        static KartFeedback klFb;
        uint8_t st = kl_state();
        if ((st & KLS_ESTOP) && speedAvgAbs >= 10) { st |= KLS_ESTOP_BRAKING; }
        if (klVlimActive)                          { st |= KLS_VLIM; }
        #ifdef REGEN_ACTIVE
        if (regenLimiting)                         { st |= KLS_REGEN_LIM; }
        #ifdef REGEN_DISSIPATE_ENABLE
        if (dissOn)                                { st |= KLS_DISSIPATE; }
        #endif
        #endif
        if (enable)                                { st |= KLS_MOTORS_ON; }
        klFb.start     = KL_START_FRAME;
        klFb.speedR    = (int16_t)rtY_Right.n_mot;
        klFb.speedL    = (int16_t)rtY_Left.n_mot;
        klFb.batV      = (int16_t)batVoltageCalib;
        klFb.temp      = (int16_t)board_temp_deg_c;
        #ifdef REGEN_ACTIVE
        klFb.iBat      = regenBatCurr;
        #else
        klFb.iBat      = dc_curr;
        #endif
        klFb.seqEcho   = kl_seqEcho();
        klFb.state     = st;
        klFb.cause     = kl_cause();
        klFb.anomalies = kl_anomalies();
        klFb.errL      = rtY_Left.z_errCode;
        klFb.errR      = rtY_Right.z_errCode;
        klFb.crc       = kl_crc16((const uint8_t *)&klFb, sizeof(klFb) - 2);
        HAL_UART_Transmit_DMA(&huart3, (uint8_t *)&klFb, sizeof(klFb));
      }
    #elif defined(FEEDBACK_SERIAL_USART2) || defined(FEEDBACK_SERIAL_USART3)
      if (main_loop_counter % 2 == 0) {    // Send data periodically every 10 ms
        Feedback.start	        = (uint16_t)SERIAL_START_FRAME;
        Feedback.cmd1           = (int16_t)input1[inIdx].cmd;
        Feedback.cmd2           = (int16_t)input2[inIdx].cmd;
        Feedback.speedR_meas	  = (int16_t)rtY_Right.n_mot;
        Feedback.speedL_meas	  = (int16_t)rtY_Left.n_mot;
#ifdef ENABLE_ODOMETRY
        Feedback.wheelR_cnt     = (int16_t)odom_r;
        Feedback.wheelL_cnt     = (int16_t)odom_l;
#endif
        Feedback.batVoltage	    = (int16_t)batVoltageCalib;
        Feedback.boardTemp	    = (int16_t)board_temp_deg_c;

        #if defined(FEEDBACK_SERIAL_USART2)
          if(__HAL_DMA_GET_COUNTER(huart2.hdmatx) == 0) {
            Feedback.cmdLed     = (uint16_t)sideboard_leds_L;
            Feedback.checksum   = (uint16_t)(Feedback.start ^ Feedback.cmd1 ^ Feedback.cmd2 ^ Feedback.speedR_meas ^ Feedback.speedL_meas
#ifdef ENABLE_ODOMETRY
                                           ^ Feedback.wheelR_cnt ^ Feedback.wheelL_cnt
#endif
                                           ^ Feedback.batVoltage ^ Feedback.boardTemp ^ Feedback.cmdLed);

            HAL_UART_Transmit_DMA(&huart2, (uint8_t *)&Feedback, sizeof(Feedback));
          }
        #endif
        #if defined(FEEDBACK_SERIAL_USART3)
          if(__HAL_DMA_GET_COUNTER(huart3.hdmatx) == 0) {
            #if defined(FEEDBACK_CMDLED_IS_CURRENT) && defined(REGEN_ACTIVE)
            Feedback.cmdLed     = (uint16_t)regenBatCurr;         // battery current [A*100], filtered, signed
            #elif defined(FEEDBACK_CMDLED_IS_CURRENT)
            Feedback.cmdLed     = (uint16_t)dc_curr;              // DC link current [A*100], unfiltered
            #else
            Feedback.cmdLed     = (uint16_t)sideboard_leds_R;
            #endif
            Feedback.checksum   = (uint16_t)(Feedback.start ^ Feedback.cmd1 ^ Feedback.cmd2 ^ Feedback.speedR_meas ^ Feedback.speedL_meas
#ifdef ENABLE_ODOMETRY
                                           ^ Feedback.wheelR_cnt ^ Feedback.wheelL_cnt
#endif
                                           ^ Feedback.batVoltage ^ Feedback.boardTemp ^ Feedback.cmdLed);

            HAL_UART_Transmit_DMA(&huart3, (uint8_t *)&Feedback, sizeof(Feedback));
          }
        #endif
      }
    #endif

    // ####### POWEROFF BY POWER-BUTTON #######
    poweroffPressCheck();

    // ####### BEEP AND EMERGENCY POWEROFF #######
    if (TEMP_POWEROFF_ENABLE && board_temp_deg_c >= TEMP_POWEROFF && speedAvgAbs < 20){  // poweroff before mainboard burns OR low bat 3
      #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("Powering off, temperature is too high\r\n");
      #endif
      poweroff();
    } else if ( BAT_DEAD_ENABLE && batVoltage < BAT_DEAD && speedAvgAbs < 20){
      #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("Powering off, battery voltage is too low\r\n");
      #endif
      poweroff();
    } else if (rtY_Left.z_errCode || rtY_Right.z_errCode) {                                           // 1 beep (low pitch): Motor error, disable motors
      enable = 0;
      beepCount(1, 24, 1);
    #ifdef KARTLINK_ENABLE
    } else if (kl_estopActive()) {                                                                    // 6 beeps (low pitch): KartLink emergency stop latched
      beepCount(6, 24, 1);
    #endif
    } else if (timeoutFlgADC) {                                                                       // 2 beeps (low pitch): ADC timeout
      beepCount(2, 24, 1);
    } else if (timeoutFlgSerial) {                                                                    // 3 beeps (low pitch): Serial timeout
      beepCount(3, 24, 1);
    } else if (timeoutFlgGen) {                                                                       // 4 beeps (low pitch): General timeout (PPM, PWM, Nunchuk)
      beepCount(4, 24, 1);
    } else if (TEMP_WARNING_ENABLE && board_temp_deg_c >= TEMP_WARNING) {                             // 5 beeps (low pitch): Mainboard temperature warning
      beepCount(5, 24, 1);
    } else if (BAT_LVL1_ENABLE && batVoltage < BAT_LVL1) {                                            // 1 beep fast (medium pitch): Low bat 1
      beepCount(0, 10, 6);
    } else if (BAT_LVL2_ENABLE && batVoltage < BAT_LVL2) {                                            // 1 beep slow (medium pitch): Low bat 2
      beepCount(0, 10, 30);
    } else if (BEEPS_BACKWARD && (((cmdR < -50 || cmdL < -50) && speedAvg < 0) || MultipleTapBrake.b_multipleTap)) { // 1 beep fast (high pitch): Backward spinning motors
      beepCount(0, 5, 1);
      backwardDrive = 1;
    } else {  // do not beep
      beepCount(0, 0, 0);
      backwardDrive = 0;
    }


    inactivity_timeout_counter++;

    // ####### INACTIVITY TIMEOUT #######
    if (abs(cmdL) > 50 || abs(cmdR) > 50) {
      inactivity_timeout_counter = 0;
    }

    #if defined(CRUISE_CONTROL_SUPPORT) || defined(STANDSTILL_HOLD_ENABLE)
      if ((abs(rtP_Left.n_cruiseMotTgt)  > 50 && rtP_Left.b_cruiseCtrlEna) || 
          (abs(rtP_Right.n_cruiseMotTgt) > 50 && rtP_Right.b_cruiseCtrlEna)) {
        inactivity_timeout_counter = 0;
      }
    #endif

    if (inactivity_timeout_counter > (INACTIVITY_TIMEOUT * 60 * 1000) / (DELAY_IN_MAIN_LOOP + 1)) {  // rest of main loop needs maybe 1ms
      #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("Powering off, wheels were inactive for too long\r\n");
      #endif
      poweroff();
    }


    // HAL_GPIO_TogglePin(LED_PORT, LED_PIN);                 // This is to measure the main() loop duration with an oscilloscope connected to LED_PIN
    // Update states
    inIdx_prev = inIdx;
    buzzerTimer_prev = buzzerTimer;
    main_loop_counter++;
    }
  }
}


// ===========================================================
/** System Clock Configuration
*/
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct;
  RCC_ClkInitTypeDef RCC_ClkInitStruct;
  RCC_PeriphCLKInitTypeDef PeriphClkInit;

  /**Initializes the CPU, AHB and APB busses clocks
    */
  RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = 16;
  RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL          = RCC_PLL_MUL16;
  HAL_RCC_OscConfig(&RCC_OscInitStruct);

  /**Initializes the CPU, AHB and APB busses clocks
    */
  RCC_ClkInitStruct.ClockType           = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource        = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider       = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider      = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider      = RCC_HCLK_DIV1;

  HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2);

  PeriphClkInit.PeriphClockSelection    = RCC_PERIPHCLK_ADC;
  // PeriphClkInit.AdcClockSelection    = RCC_ADCPCLK2_DIV8;  // 8 MHz
  PeriphClkInit.AdcClockSelection       = RCC_ADCPCLK2_DIV4;  // 16 MHz
  HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit);

  /**Configure the Systick interrupt time
    */
  HAL_SYSTICK_Config(HAL_RCC_GetHCLKFreq() / 1000);

  /**Configure the Systick
    */
  HAL_SYSTICK_CLKSourceConfig(SYSTICK_CLKSOURCE_HCLK);

  /* SysTick_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
}
