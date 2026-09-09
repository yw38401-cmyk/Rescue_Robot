#include "pc0_servo_center.h"

#include "main.h"
#include "tim.h"

volatile int32_t g_pc0_servo_angle_mdeg = PC0_SERVO_CENTER_ANGLE_MDEG;
volatile uint16_t g_pc0_servo_pulse_us = PC0_SERVO_CENTER_PULSE_US;
volatile uint8_t g_pc0_servo_enabled = 0U;
volatile uint8_t g_pc0_servo_locked = 0U;

uint16_t PC0ServoCenter_AngleMilliDegToPulse(int32_t angle_mdeg)
{
  uint32_t positive_angle_mdeg;
  uint32_t pulse_offset_us;

  if (angle_mdeg <= 0L)
  {
    return PC0_SERVO_MIN_PULSE_US;
  }
  if (angle_mdeg >= 270000L)
  {
    return PC0_SERVO_MAX_PULSE_US;
  }

  positive_angle_mdeg = (uint32_t)angle_mdeg;
  /* 270000 mdeg / 2000 us = 135 mdeg/us，加67实现四舍五入。 */
  pulse_offset_us = (positive_angle_mdeg + 67U) / 135U;
  return (uint16_t)(PC0_SERVO_MIN_PULSE_US + pulse_offset_us);
}

static void PC0ServoCenter_SetPC0Low(void)
{
  SERVO_1_GPIO_Port->BSRR = ((uint32_t)SERVO_1_Pin << 16U);
}

static void PC0ServoCenter_SetPC1Low(void)
{
  SERVO_2_GPIO_Port->BSRR = ((uint32_t)SERVO_2_Pin << 16U);
}

static void PC0ServoCenter_SetPC0High(void)
{
  SERVO_1_GPIO_Port->BSRR = (uint32_t)SERVO_1_Pin;
}

HAL_StatusTypeDef PC0ServoCenter_Init(void)
{
  /* 所有变量和TIM5准备完成前，PC0和PC1均保持低电平。 */
  PC0ServoCenter_SetPC0Low();
  PC0ServoCenter_SetPC1Low();

  g_pc0_servo_angle_mdeg = PC0_SERVO_CENTER_ANGLE_MDEG;
  g_pc0_servo_pulse_us =
      PC0ServoCenter_AngleMilliDegToPulse(g_pc0_servo_angle_mdeg);
  g_pc0_servo_enabled = 0U;
  g_pc0_servo_locked = 0U;

  __HAL_TIM_SET_COUNTER(&htim5, 0U);
  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, g_pc0_servo_pulse_us);
  if (HAL_TIM_Base_Start_IT(&htim5) != HAL_OK)
  {
    PC0ServoCenter_EmergencyStop();
    return HAL_ERROR;
  }

  /* TIM5 CH1只提供内部边沿时刻，PC0仍是普通GPIO。 */
  __HAL_TIM_ENABLE_IT(&htim5, TIM_IT_CC1);
  g_pc0_servo_enabled = 1U;
  return HAL_OK;
}

void PC0ServoCenter_Task(void)
{
  /* 本专用固件永远不驱动PC1/JP308。 */
  PC0ServoCenter_SetPC1Low();
}

void PC0ServoCenter_EmergencyStop(void)
{
  g_pc0_servo_locked = 1U;
  g_pc0_servo_enabled = 0U;
  if (htim5.Instance == TIM5)
  {
    __HAL_TIM_DISABLE_IT(&htim5, TIM_IT_CC1);
    (void)HAL_TIM_Base_Stop_IT(&htim5);
  }
  PC0ServoCenter_SetPC0Low();
  PC0ServoCenter_SetPC1Low();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM5)
  {
    return;
  }

  PC0ServoCenter_SetPC0Low();
  PC0ServoCenter_SetPC1Low();
  if ((g_pc0_servo_enabled == 0U) || (g_pc0_servo_locked != 0U))
  {
    return;
  }

  g_pc0_servo_angle_mdeg = PC0_SERVO_CENTER_ANGLE_MDEG;
  g_pc0_servo_pulse_us = PC0_SERVO_CENTER_PULSE_US;
  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1,
                        PC0_SERVO_CENTER_PULSE_US);
  PC0ServoCenter_SetPC0High();
}

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
  if ((htim->Instance == TIM5) &&
      (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1))
  {
    PC0ServoCenter_SetPC0Low();
  }
}
