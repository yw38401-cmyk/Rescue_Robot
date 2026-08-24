#include "buzzer_test.h"

#include "main.h"

#include <stdint.h>

#define BUZZER_TEST_ON_TIME_MS  (300U)

static uint32_t s_beep_started_ms;
static uint32_t s_beep_duration_ms;
static uint32_t s_pattern_off_time_ms;
static uint8_t s_pattern_remaining;
static uint8_t s_pattern_is_on;
static uint8_t s_alternating_pattern;
static uint32_t s_pattern_short_time_ms;
static uint32_t s_pattern_long_time_ms;
static uint8_t s_beep_active;
static uint8_t s_continuous_alarm;

void BuzzerTest_Init(void)
{
  BuzzerTest_Beep(BUZZER_TEST_ON_TIME_MS);
}

void BuzzerTest_Beep(uint32_t duration_ms)
{
  /*
   * PA10 is configured as a push-pull output by MX_GPIO_Init().
   * A high level enables the on-board active buzzer.
   */
  if (s_continuous_alarm != 0U) { return; }
  s_beep_started_ms = HAL_GetTick();
  s_beep_duration_ms = duration_ms;
  s_pattern_off_time_ms = 0U;
  s_pattern_remaining = 1U;
  s_pattern_is_on = 1U;
  s_alternating_pattern = 0U;
  s_beep_active = 1U;
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}

void BuzzerTest_BeepPattern(uint8_t count,
                            uint32_t on_time_ms,
                            uint32_t off_time_ms)
{
  if (s_continuous_alarm != 0U) { return; }
  if ((count == 0U) || (on_time_ms == 0U))
  {
    BuzzerTest_Stop();
    return;
  }
  s_beep_started_ms = HAL_GetTick();
  s_beep_duration_ms = on_time_ms;
  s_pattern_off_time_ms = off_time_ms;
  s_pattern_remaining = count;
  s_pattern_is_on = 1U;
  s_alternating_pattern = 0U;
  s_beep_active = 1U;
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}

void BuzzerTest_ShortLongPattern(uint8_t repeats,
                                 uint32_t short_time_ms,
                                 uint32_t long_time_ms,
                                 uint32_t off_time_ms)
{
  if (s_continuous_alarm != 0U) { return; }
  if ((repeats == 0U) || (repeats > 127U) ||
      (short_time_ms == 0U) || (long_time_ms == 0U))
  {
    BuzzerTest_Stop();
    return;
  }
  s_beep_started_ms = HAL_GetTick();
  s_beep_duration_ms = short_time_ms;
  s_pattern_short_time_ms = short_time_ms;
  s_pattern_long_time_ms = long_time_ms;
  s_pattern_off_time_ms = off_time_ms;
  s_pattern_remaining = (uint8_t)(repeats * 2U);
  s_pattern_is_on = 1U;
  s_alternating_pattern = 1U;
  s_beep_active = 1U;
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}

void BuzzerTest_Task(void)
{
  uint32_t elapsed_ms;
  if (s_continuous_alarm != 0U)
  {
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
    return;
  }
  if (s_beep_active == 0U) { return; }
  elapsed_ms = (uint32_t)(HAL_GetTick() - s_beep_started_ms);
  if ((s_pattern_is_on != 0U) && (elapsed_ms >= s_beep_duration_ms))
  {
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
    if (s_pattern_remaining <= 1U)
    {
      BuzzerTest_Stop();
    }
    else
    {
      --s_pattern_remaining;
      s_pattern_is_on = 0U;
      s_beep_started_ms = HAL_GetTick();
    }
  }
  else if ((s_pattern_is_on == 0U) &&
           (elapsed_ms >= s_pattern_off_time_ms))
  {
    s_pattern_is_on = 1U;
    if (s_alternating_pattern != 0U)
    {
      /* 剩余音数为奇数时播放长音：6短、5长、4短…… */
      if ((s_pattern_remaining & 1U) != 0U)
      {
        s_beep_duration_ms = s_pattern_long_time_ms;
      }
      else
      {
        s_beep_duration_ms = s_pattern_short_time_ms;
      }
    }
    s_beep_started_ms = HAL_GetTick();
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
  }
}

void BuzzerTest_Stop(void)
{
  if (s_continuous_alarm != 0U) { return; }
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
  s_pattern_remaining = 0U;
  s_pattern_is_on = 0U;
  s_alternating_pattern = 0U;
  s_beep_active = 0U;
}

void BuzzerTest_ContinuousAlarm(void)
{
  s_continuous_alarm = 1U;
  s_pattern_remaining = 0U;
  s_pattern_is_on = 0U;
  s_alternating_pattern = 0U;
  s_beep_active = 0U;
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}
