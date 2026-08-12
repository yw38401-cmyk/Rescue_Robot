#include "pb3_buzzer.h"

volatile bool g_pb3_buzzer_active = false;

/* PB3最近一次直接读取到的电平。 */
static GPIO_PinState s_pb3_sampled;
/* PB3经过30 ms消抖后确认的电平。 */
static GPIO_PinState s_pb3_stable;
/* 最近一次原始电平变化的时间。 */
static uint32_t s_pb3_changed_ms;
/* 最近一次蜂鸣器开始发声的时间。 */
static uint32_t s_beep_started_ms;

/**
 * @brief  立即关闭PA10蜂鸣器。
 */
void Pb3Buzzer_Stop(void)
{
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
  g_pb3_buzzer_active = false;
}

/**
 * @brief  初始化独立PB3蜂鸣确认功能。
 * @note   本模块只读取PB3和控制PA10，与ADC、电压和电机状态无关。
 */
void Pb3Buzzer_Init(void)
{
  uint32_t now = HAL_GetTick();

  Pb3Buzzer_Stop();
  s_beep_started_ms = now;

  s_pb3_sampled = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  s_pb3_stable = s_pb3_sampled;
  s_pb3_changed_ms = now;
}

/**
 * @brief  持续扫描PB3；每次确认新的按下沿后蜂鸣器响300 ms。
 * @note   不使用HAL_Delay，必须在while(1)中持续调用。
 */
void Pb3Buzzer_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t stable_time_ms;
  uint32_t beep_time_ms;
  GPIO_PinState current_pin;

  /* 先处理蜂鸣器到时关闭。 */
  if (g_pb3_buzzer_active)
  {
    beep_time_ms = (uint32_t)(now - s_beep_started_ms);
    if (beep_time_ms >= PB3_BUZZER_ON_TIME_MS)
    {
      Pb3Buzzer_Stop();
    }
  }

  current_pin = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);

  if (current_pin != s_pb3_sampled)
  {
    /* 原始电平刚发生变化，重新开始30 ms消抖计时。 */
    s_pb3_sampled = current_pin;
    s_pb3_changed_ms = now;
  }

  if (s_pb3_sampled == s_pb3_stable)
  {
    return;
  }

  stable_time_ms = (uint32_t)(now - s_pb3_changed_ms);
  if (stable_time_ms < PB3_BUZZER_DEBOUNCE_MS)
  {
    return;
  }

  /* 电平稳定满30 ms，接受这次按下或松开变化。 */
  s_pb3_stable = s_pb3_sampled;

  if (s_pb3_stable == GPIO_PIN_RESET)
  {
    /* PB3为上拉输入，稳定低电平表示按键按下。 */
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
    g_pb3_buzzer_active = true;
    s_beep_started_ms = now;
  }
}
