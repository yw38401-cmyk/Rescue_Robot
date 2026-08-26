#ifndef MOTOR_FEEDFORWARD_H
#define MOTOR_FEEDFORWARD_H

#include <stdint.h>

typedef enum
{
  MOTOR_FEEDFORWARD_REVERSE = -1,
  MOTOR_FEEDFORWARD_STOP = 0,
  MOTOR_FEEDFORWARD_FORWARD = 1
} MotorFeedforwardDirection;

/*
 * 65 mm轮的PWM域逐轮前馈。wheel_index顺序固定为M1、M2、M3、M4。
 * 电池ADC分压尚未标定，因此正式版不保留未使用的“伪电压补偿”路径。
 */
uint16_t MotorFeedforward_Calculate(uint8_t wheel_index,
                                    MotorFeedforwardDirection direction,
                                    float target_counts_per_20ms,
                                    uint16_t pwm_limit_counts);

#endif
