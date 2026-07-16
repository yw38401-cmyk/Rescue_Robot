#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/*
 * GX-ROBO2026 + STM32F405RGT6 rescue robot hardware mapping.
 * Mapping source: GX-ROBO2026 hardware reference manual V1.0.
 *
 * Deliberate usable combination:
 *   left motor  = JP302 / M3 / TIM3_CH1
 *   right motor = JP303 / M4 / TIM3_CH4
 *   left encoder  = JP501 / TIM8_CH1+CH2
 *   right encoder = JP503 / TIM1_CH1+CH2
 *
 * This avoids the timer conflicts in the manual's M1/M2 and encoder 1/3
 * mappings. Do not change this combination without checking timer AFs.
 */

#include "main.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* JP100: UART4 TX=PC10, RX=PC11. RDK TX -> PC11, RDK RX -> PC10. */
#define RDK_UART                    huart4

/* JP100: UART5 TX=PC12, RX=PD2. JY901P TX -> PD2, RX -> PC12. */
#define IMU_UART                    huart5

/* M3/M4 PWM: TIM3, 20 kHz, PSC=3, counter period = 1049. */
#define MOTOR_PWM_TIM               htim3
#define MOTOR_LEFT_PWM_CHANNEL      TIM_CHANNEL_1
#define MOTOR_RIGHT_PWM_CHANNEL     TIM_CHANNEL_4
#define MOTOR_PWM_MAX               1049

/* Valid independent hardware encoder timers, counter period = 65535. */
#define MOTOR_LEFT_ENCODER_TIM      htim8
#define MOTOR_RIGHT_ENCODER_TIM     htim1

/* Board motor direction pins: left=M3, right=M4. */
#define LEFT_IN1_GPIO_Port          M3_IN1_GPIO_Port
#define LEFT_IN1_Pin                M3_IN1_Pin       /* PA7 */
#define LEFT_IN2_GPIO_Port          M3_IN2_GPIO_Port
#define LEFT_IN2_Pin                M3_IN2_Pin       /* PC4 */
#define RIGHT_IN1_GPIO_Port         M4_IN1_GPIO_Port
#define RIGHT_IN1_Pin               M4_IN1_Pin       /* PC5 */
#define RIGHT_IN2_GPIO_Port         M4_IN2_GPIO_Port
#define RIGHT_IN2_Pin               M4_IN2_Pin       /* PB0 */

/* STBY is fixed high on this board; no GPIO control is required. */

/* Board key S600 / KEY1 / PB10: internal pull-up, active low. */
#define START_KEY_GPIO_Port         KEY1_GPIO_Port
#define START_KEY_Pin               KEY1_Pin

/* Two arm servos use software PWM: JP304=PC13, JP305=PC14. */
#define ARM_LEFT_GPIO_Port          SERVO_1_GPIO_Port
#define ARM_LEFT_Pin                SERVO_1_Pin
#define ARM_RIGHT_GPIO_Port         SERVO_2_GPIO_Port
#define ARM_RIGHT_Pin               SERVO_2_Pin
#define ARM_SOFT_PWM_TIM            htim5
#define ARM_PWM_TICK_US             10U
#define ARM_PWM_FRAME_TICKS         2000U       /* 20 ms / 50 Hz */

/* Optional external bump switches. Keep disabled until their JP100 pins are
   confirmed. When enabled, configure both inputs pull-up and active low. */
#define USE_BUMPER_SWITCHES         0
#if USE_BUMPER_SWITCHES
#define BUMPER_LEFT_GPIO_Port       BUMP_L_GPIO_Port
#define BUMPER_LEFT_Pin             BUMP_L_Pin
#define BUMPER_RIGHT_GPIO_Port      BUMP_R_GPIO_Port
#define BUMPER_RIGHT_Pin            BUMP_R_Pin
#endif

/* Board battery monitor: PC3 / ADC1_IN13, Rtop=100k, Rbottom=10k. */
#define USE_BATTERY_MONITOR         1
#define BATTERY_ADC                 hadc1
#define BATTERY_DIVIDER_RATIO       11.0f
#define BATTERY_CELLS               3U
#define BATTERY_LOW_PER_CELL_V      3.50f
/* CubeMX labels: BUZZER on PA10, active high. */

/* Chassis calibration: replace with measured values. */
#define WHEEL_DIAMETER_MM           65.0f
#define WHEEL_TRACK_MM              175.0f
#define ENCODER_COUNTS_PER_WHEEL_REV 1320.0f
#define CONTROL_PERIOD_MS           10U

/* Speed limits used by the STM32 safety layer. */
#define MAX_LINEAR_MM_S             700
#define MAX_ANGULAR_DEG_S           220
#define MAX_WHEEL_MM_S              850.0f

/* PID starting values; tune with the wheels off the ground first. */
#define SPEED_KP                    1.15f
#define SPEED_KI                    3.20f
#define SPEED_KD                    0.002f

/* Servo pulse widths. Calibrate with the linkages removed. */
#define ARM_LEFT_OPEN_US            1050U
#define ARM_LEFT_CLOSE_US           1850U
#define ARM_RIGHT_OPEN_US           1950U
#define ARM_RIGHT_CLOSE_US          1150U

/* Fail-safe timings. */
#define RDK_TIMEOUT_MS              350U
#define MOTION_COMMAND_TIMEOUT_MS   250U
#define COLLISION_RECOVER_MS        650U
#define STALL_DETECT_MS             500U

#endif
