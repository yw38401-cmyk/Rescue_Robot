#include "buzzer_test.h"

#include "main.h"

#include <stdint.h>

#define BUZZER_TEST_ON_TIME_MS  (300U)

static uint32_t s_beep_started_ms;
static uint8_t s_beep_active;
static uint8_t s_continuous_alarm_latched;

void BuzzerTest_Init(void)
{
  /*
   * PA10 is configured as a push-pull output by MX_GPIO_Init().
   * A high level enables the on-board active buzzer.
   */
  s_beep_started_ms = HAL_GetTick();
  s_beep_active = 1U;
  s_continuous_alarm_latched = 0U;
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}

void BuzzerTest_Task(void)
{
  if (s_continuous_alarm_latched != 0U)
  {
    /* 低压已锁存：每轮主循环都维持长鸣，不依赖RDK或按钮。 */
    s_beep_active = 1U;
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
    return;
  }
  if ((s_beep_active != 0U) &&
      ((uint32_t)(HAL_GetTick() - s_beep_started_ms) >= BUZZER_TEST_ON_TIME_MS))
  {
    BuzzerTest_Stop();
  }
}

void BuzzerTest_LatchContinuousAlarm(void)
{
  s_continuous_alarm_latched = 1U;
  s_beep_active = 1U;
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}

int BuzzerTest_IsContinuousAlarmLatched(void)
{
  return (s_continuous_alarm_latched != 0U) ? 1 : 0;
}

void BuzzerTest_Stop(void)
{
  if (s_continuous_alarm_latched != 0U)
  {
    /* 安全报警不能被普通的短鸣停止调用清除。 */
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
    return;
  }
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
  s_beep_active = 0U;
}
