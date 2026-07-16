#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "main.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"

/* CubeMX peripheral mapping. */
#define RDK_UART                       huart4
#define IMU_UART                       huart5

#define MOTOR_PWM_TIM                  htim3
#define MOTOR_LEFT_PWM_CHANNEL         TIM_CHANNEL_1
#define MOTOR_RIGHT_PWM_CHANNEL        TIM_CHANNEL_4
#define MOTOR_PWM_MAX                  1049

#define MOTOR_LEFT_ENCODER_TIM         htim8
#define MOTOR_RIGHT_ENCODER_TIM        htim1

#define LEFT_IN1_GPIO_Port             M3_IN1_GPIO_Port
#define LEFT_IN1_Pin                   M3_IN1_Pin
#define LEFT_IN2_GPIO_Port             M3_IN2_GPIO_Port
#define LEFT_IN2_Pin                   M3_IN2_Pin
#define RIGHT_IN1_GPIO_Port            M4_IN1_GPIO_Port
#define RIGHT_IN1_Pin                  M4_IN1_Pin
#define RIGHT_IN2_GPIO_Port            M4_IN2_GPIO_Port
#define RIGHT_IN2_Pin                  M4_IN2_Pin

#define START_KEY_GPIO_Port            KEY1_GPIO_Port
#define START_KEY_Pin                  KEY1_Pin

#define ARM_LEFT_GPIO_Port             SERVO_1_GPIO_Port
#define ARM_LEFT_Pin                   SERVO_1_Pin
#define ARM_RIGHT_GPIO_Port            SERVO_2_GPIO_Port
#define ARM_RIGHT_Pin                  SERVO_2_Pin
#define ARM_SOFT_PWM_TIM               htim5
#define ARM_PWM_TICK_US                10U
#define ARM_PWM_FRAME_TICKS            2000U

#define BATTERY_ADC                    hadc1
#define BATTERY_DIVIDER_RATIO          11.0f
/* TODO: Confirm the installed battery is 3S before enabling real-vehicle use. */
#define BATTERY_CELLS                  3U
#define BATTERY_LOW_PER_CELL_V         3.50f

/* TODO: Replace all chassis values below with measured hardware values. */
#define WHEEL_DIAMETER_MM              65.0f
#define WHEEL_TRACK_MM                 175.0f
#define ENCODER_COUNTS_PER_WHEEL_REV   1320.0f
#define CONTROL_PERIOD_MS              10U

#define MAX_LINEAR_MM_S                700
#define MAX_ANGULAR_DEG_S              220
#define MAX_WHEEL_MM_S                 850.0f

#define SPEED_KP                       1.15f
#define SPEED_KI                       3.20f
#define SPEED_KD                       0.002f

/* TODO: Calibrate with linkages removed before powering the servos in the robot. */
#define ARM_LEFT_OPEN_US               1050U
#define ARM_LEFT_CLOSE_US              1850U
#define ARM_RIGHT_OPEN_US              1950U
#define ARM_RIGHT_CLOSE_US             1150U

#define RDK_TIMEOUT_MS                 350U
#define MOTION_COMMAND_TIMEOUT_MS      250U
#define IMU_TIMEOUT_MS                 300U
#define COLLISION_RECOVER_MS           650U
#define STALL_DETECT_MS                500U

/* No bumper GPIOs have been confirmed yet. */
#define USE_BUMPER_SWITCHES            0

#endif
