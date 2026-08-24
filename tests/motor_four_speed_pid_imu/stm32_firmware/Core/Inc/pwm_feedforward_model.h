#ifndef PWM_FEEDFORWARD_MODEL_H
#define PWM_FEEDFORWARD_MODEL_H

#include <stdint.h>

typedef enum
{
  PWM_FEEDFORWARD_REVERSE = -1,
  PWM_FEEDFORWARD_STOP = 0,
  PWM_FEEDFORWARD_FORWARD = 1
} PwmFeedforwardDirection;

/*
 * 根据落地开环辨识得到的 PWM = kS + kV * speed 计算四轮前馈。
 * wheel_index 顺序固定为 M1左后、M2右后、M3左前、M4右前。
 * target_counts_per_20ms 是沿所选方向的速度幅值，负数按幅值处理。
 */
uint16_t PwmFeedforwardModel_Calculate(
    uint8_t wheel_index,
    PwmFeedforwardDirection direction,
    float target_counts_per_20ms,
    uint16_t pwm_limit_counts);

#endif
