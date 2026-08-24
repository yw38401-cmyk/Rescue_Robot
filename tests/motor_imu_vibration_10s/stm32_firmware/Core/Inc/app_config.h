/**
  ******************************************************************************
  * @file    app_config.h
  * @brief   机器人应用层与 CubeMX 硬件名称之间的映射。
  *
  * 本文件只保存已经由 .ioc、main.h 和原理/接线资料确认的映射。
  * 未经实车标定的轮径、PID、舵机脉宽、电池阈值等参数不得在这里猜测。
  * CubeMX 重新生成代码后，应用层只需要继续引用这里的 APP_* 名称。
  ******************************************************************************
  */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "main.h"
#include "tim.h"

/* 三个外接按钮：内部上拉、按下接地，因此 GPIO_PIN_RESET 表示按下。 */
#define APP_KEY_START_GPIO_PORT        KEY_START_GPIO_Port
#define APP_KEY_START_PIN              KEY_START_Pin
#define APP_KEY_RED_GPIO_PORT          KEY_RED_GPIO_Port
#define APP_KEY_RED_PIN                KEY_RED_Pin
#define APP_KEY_BLUE_GPIO_PORT         KEY_BLUE_GPIO_Port
#define APP_KEY_BLUE_PIN               KEY_BLUE_Pin

/*
 * 四驱机械位置：M3左前、M4右前、M1左后、M2右后。
 * M1使用PA0/TIM5_CH1，M2使用PA5/TIM2_CH1；不同占空比架空实车
 * 已确认两路可以独立调速。正式运动状态机完成前仍只允许安全清零。
 */
#define APP_MOTOR_PWM_TIMER            htim3
#define APP_MOTOR_M3_PWM_CHANNEL       TIM_CHANNEL_1
#define APP_MOTOR_M4_PWM_CHANNEL       TIM_CHANNEL_4
#define APP_MOTOR_M1_PWM_TIMER         htim5
#define APP_MOTOR_M1_PWM_CHANNEL       TIM_CHANNEL_1
#define APP_MOTOR_M2_PWM_TIMER         htim2
#define APP_MOTOR_M2_PWM_CHANNEL       TIM_CHANNEL_1

/*
 * M1～M4 方向引脚映射。八个方向引脚和四个 PWM 输出全部为零时，
 * 应用层才把它定义为四驱默认停车状态。
 */
#define APP_MOTOR_M1_IN1_GPIO_PORT     M1_IN1_GPIO_Port
#define APP_MOTOR_M1_IN1_PIN           M1_IN1_Pin
#define APP_MOTOR_M1_IN2_GPIO_PORT     M1_IN2_GPIO_Port
#define APP_MOTOR_M1_IN2_PIN           M1_IN2_Pin
#define APP_MOTOR_M2_IN1_GPIO_PORT     M2_IN1_GPIO_Port
#define APP_MOTOR_M2_IN1_PIN           M2_IN1_Pin
#define APP_MOTOR_M2_IN2_GPIO_PORT     M2_IN2_GPIO_Port
#define APP_MOTOR_M2_IN2_PIN           M2_IN2_Pin
#define APP_MOTOR_M3_IN1_GPIO_PORT     M3_IN1_GPIO_Port
#define APP_MOTOR_M3_IN1_PIN           M3_IN1_Pin
#define APP_MOTOR_M3_IN2_GPIO_PORT     M3_IN2_GPIO_Port
#define APP_MOTOR_M3_IN2_PIN           M3_IN2_Pin
#define APP_MOTOR_M4_IN1_GPIO_PORT     M4_IN1_GPIO_Port
#define APP_MOTOR_M4_IN1_PIN           M4_IN1_Pin
#define APP_MOTOR_M4_IN2_GPIO_PORT     M4_IN2_GPIO_Port
#define APP_MOTOR_M4_IN2_PIN           M4_IN2_Pin

/*
 * 按钮原始电平连续保持该时间后，才更新为稳定状态。
 * TODO：用最终按钮、线束和电机供电环境验证 30 ms 是否足够抗干扰。
 */
#define APP_BUTTON_DEBOUNCE_MS         30U

#endif /* APP_CONFIG_H */
