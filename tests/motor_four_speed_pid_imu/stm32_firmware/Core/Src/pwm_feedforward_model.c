#include "pwm_feedforward_model.h"

typedef struct
{
  float ks;
  float kv;
} PwmFeedforwardCoefficients;

/* 2026-08-19 落地辨识结果；架空数据只用于交叉检查，不写入正式参数。 */
static const PwmFeedforwardCoefficients s_forward[4] =
{
  {36.458111f, 3.427680f},
  {37.745212f, 3.383716f},
  {36.416105f, 3.431538f},
  {38.487232f, 3.374063f}
};

static const PwmFeedforwardCoefficients s_reverse[4] =
{
  {46.813723f, 3.165223f},
  {43.373524f, 3.248331f},
  {45.730343f, 3.181378f},
  {44.959423f, 3.195151f}
};

uint16_t PwmFeedforwardModel_Calculate(
    uint8_t wheel_index,
    PwmFeedforwardDirection direction,
    float target_counts_per_20ms,
    uint16_t pwm_limit_counts)
{
  const PwmFeedforwardCoefficients *coefficients;
  float target_magnitude = target_counts_per_20ms;
  float pwm;

  if ((wheel_index >= 4U) || (pwm_limit_counts == 0U) ||
      (direction == PWM_FEEDFORWARD_STOP) ||
      (target_counts_per_20ms == 0.0f))
  {
    return 0U;
  }

  if (direction == PWM_FEEDFORWARD_FORWARD)
  {
    coefficients = &s_forward[wheel_index];
  }
  else if (direction == PWM_FEEDFORWARD_REVERSE)
  {
    coefficients = &s_reverse[wheel_index];
  }
  else
  {
    return 0U;
  }

  if (target_magnitude < 0.0f)
  {
    target_magnitude = -target_magnitude;
  }
  pwm = coefficients->ks + coefficients->kv * target_magnitude;
  if (pwm <= 0.0f)
  {
    return 0U;
  }
  if (pwm >= (float)pwm_limit_counts)
  {
    return pwm_limit_counts;
  }
  return (uint16_t)(pwm + 0.5f);
}
