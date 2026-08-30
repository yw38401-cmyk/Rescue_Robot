#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "buzzer_test.h"
#include "main.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};

static uint32_t mock_tick;
static GPIO_PinState buzzer_level = GPIO_PIN_RESET;

uint32_t HAL_GetTick(void) { return mock_tick; }

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  assert(port == BUZZER_GPIO_Port);
  assert(pin == BUZZER_Pin);
  buzzer_level = state;
}

int main(void)
{
  mock_tick = 0U;
  BuzzerTest_Init();
  assert(buzzer_level == GPIO_PIN_SET);
  assert(!BuzzerTest_IsContinuousAlarmLatched());

  mock_tick = 299U;
  BuzzerTest_Task();
  assert(buzzer_level == GPIO_PIN_SET);
  mock_tick = 300U;
  BuzzerTest_Task();
  assert(buzzer_level == GPIO_PIN_RESET);

  BuzzerTest_Init();
  mock_tick = 100U;
  BuzzerTest_LatchContinuousAlarm();
  assert(BuzzerTest_IsContinuousAlarmLatched());
  assert(buzzer_level == GPIO_PIN_SET);

  mock_tick = 10000U;
  BuzzerTest_Task();
  assert(buzzer_level == GPIO_PIN_SET);
  BuzzerTest_Stop();
  assert(buzzer_level == GPIO_PIN_SET);

  puts("buzzer_test host tests passed");
  return 0;
}
