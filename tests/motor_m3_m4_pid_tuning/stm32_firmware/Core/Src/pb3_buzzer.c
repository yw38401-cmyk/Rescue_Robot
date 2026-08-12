#include "pb3_buzzer.h"

volatile bool g_pb3_buzzer_active = false;
volatile uint32_t g_pb3_buzzer_press_count = 0U;

static GPIO_PinState s_pb3_sampled;
static GPIO_PinState s_pb3_stable;
static uint32_t s_pb3_changed_ms;
static uint32_t s_beep_started_ms;

void Pb3Buzzer_Stop(void)
{
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
  g_pb3_buzzer_active = false;
}

void Pb3Buzzer_Init(void)
{
  uint32_t now = HAL_GetTick();

  Pb3Buzzer_Stop();
  g_pb3_buzzer_press_count = 0U;
  s_beep_started_ms = now;
  s_pb3_sampled = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  s_pb3_stable = s_pb3_sampled;
  s_pb3_changed_ms = now;
}

void Pb3Buzzer_Task(void)
{
  uint32_t now = HAL_GetTick();
  GPIO_PinState current_pin;

  if (g_pb3_buzzer_active &&
      ((uint32_t)(now - s_beep_started_ms) >= PB3_BUZZER_ON_TIME_MS))
  {
    Pb3Buzzer_Stop();
  }

  current_pin = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  if (current_pin != s_pb3_sampled)
  {
    s_pb3_sampled = current_pin;
    s_pb3_changed_ms = now;
  }

  if (s_pb3_sampled == s_pb3_stable)
  {
    return;
  }
  if ((uint32_t)(now - s_pb3_changed_ms) < PB3_BUZZER_DEBOUNCE_MS)
  {
    return;
  }

  s_pb3_stable = s_pb3_sampled;
  if (s_pb3_stable == GPIO_PIN_RESET)
  {
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
    g_pb3_buzzer_active = true;
    g_pb3_buzzer_press_count++;
    s_beep_started_ms = now;
  }
}
