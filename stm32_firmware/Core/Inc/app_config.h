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
 * 两路底盘 PWM 映射。
 * 当前安全阶段只把比较值写为 0，尚未开放任何非零 PWM。
 */
#define APP_MOTOR_PWM_TIMER            htim3
#define APP_MOTOR_LEFT_PWM_CHANNEL     TIM_CHANNEL_1
#define APP_MOTOR_RIGHT_PWM_CHANNEL    TIM_CHANNEL_4

/*
 * 两侧电机方向引脚映射。
 * 四个方向引脚全部输出低电平时，应用层把它定义为默认停车状态。
 */
#define APP_MOTOR_LEFT_IN1_GPIO_PORT   M3_IN1_GPIO_Port
#define APP_MOTOR_LEFT_IN1_PIN         M3_IN1_Pin
#define APP_MOTOR_LEFT_IN2_GPIO_PORT   M3_IN2_GPIO_Port
#define APP_MOTOR_LEFT_IN2_PIN         M3_IN2_Pin
#define APP_MOTOR_RIGHT_IN1_GPIO_PORT  M4_IN1_GPIO_Port
#define APP_MOTOR_RIGHT_IN1_PIN        M4_IN1_Pin
#define APP_MOTOR_RIGHT_IN2_GPIO_PORT  M4_IN2_GPIO_Port
#define APP_MOTOR_RIGHT_IN2_PIN        M4_IN2_Pin

/*
 * 按钮原始电平连续保持该时间后，才更新为稳定状态。
 * TODO：用最终按钮、线束和电机供电环境验证 30 ms 是否足够抗干扰。
 */
#define APP_BUTTON_DEBOUNCE_MS         30U

#endif /* APP_CONFIG_H */
