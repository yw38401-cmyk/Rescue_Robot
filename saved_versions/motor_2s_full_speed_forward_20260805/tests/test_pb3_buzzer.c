#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "pb3_buzzer.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};

static uint32_t mock_tick;
static GPIO_PinState pb3_state = GPIO_PIN_SET;
static GPIO_PinState buzzer_state = GPIO_PIN_RESET;

uint32_t HAL_GetTick(void)
{
  return mock_tick;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  if ((port == KEY_START_GPIO_Port) && (pin == KEY_START_Pin))
  {
    return pb3_state;
  }
  return GPIO_PIN_SET;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port,
                       uint16_t pin,
                       GPIO_PinState state)
{
  if ((port == BUZZER_GPIO_Port) && (pin == BUZZER_Pin))
  {
    buzzer_state = state;
  }
}

static void TaskAfter(uint32_t milliseconds)
{
  mock_tick += milliseconds;
  Pb3Buzzer_Task();
}

int main(void)
{
  Pb3Buzzer_Init();
  assert(buzzer_state == GPIO_PIN_RESET);
  assert(!g_pb3_buzzer_active);

  /* PB3低电平不足30 ms时不能误触发。 */
  pb3_state = GPIO_PIN_RESET;
  Pb3Buzzer_Task();
  TaskAfter(PB3_BUZZER_DEBOUNCE_MS - 1U);
  assert(buzzer_state == GPIO_PIN_RESET);

  /* 稳定到30 ms后立即拉高PA10。 */
  TaskAfter(1U);
  assert(buzzer_state == GPIO_PIN_SET);
  assert(g_pb3_buzzer_active);

  /* 299 ms时仍响，300 ms到时自动关闭。 */
  TaskAfter(PB3_BUZZER_ON_TIME_MS - 1U);
  assert(buzzer_state == GPIO_PIN_SET);
  TaskAfter(1U);
  assert(buzzer_state == GPIO_PIN_RESET);
  assert(!g_pb3_buzzer_active);

  puts("pb3_buzzer host tests passed");
  return 0;
}
