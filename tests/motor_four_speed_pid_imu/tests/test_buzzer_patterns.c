#include <assert.h>
#include <stdbool.h>
#include <stdio.h>

#include "buzzer_test.h"
#include "main.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};

static uint32_t tick;

uint32_t HAL_GetTick(void) { return tick; }

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  (void)port;
  (void)pin;
  return GPIO_PIN_SET;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  if (state == GPIO_PIN_SET) { port->IDR |= pin; }
  else { port->IDR &= (uint32_t)(~pin); }
}

static bool BuzzerIsOn(void)
{
  return (BUZZER_GPIO_Port->IDR & BUZZER_Pin) != 0U;
}

static void AdvanceTo(uint32_t target_tick)
{
  tick = target_tick;
  BuzzerTest_Task();
}

int main(void)
{
  BuzzerTest_ShortLongPattern(3U, 100U, 300U, 50U);
  assert(BuzzerIsOn());
  AdvanceTo(100U);  assert(!BuzzerIsOn());
  AdvanceTo(150U);  assert(BuzzerIsOn());
  AdvanceTo(450U);  assert(!BuzzerIsOn());
  AdvanceTo(500U);  assert(BuzzerIsOn());
  AdvanceTo(600U);  assert(!BuzzerIsOn());
  AdvanceTo(650U);  assert(BuzzerIsOn());
  AdvanceTo(950U);  assert(!BuzzerIsOn());
  AdvanceTo(1000U); assert(BuzzerIsOn());
  AdvanceTo(1100U); assert(!BuzzerIsOn());
  AdvanceTo(1150U); assert(BuzzerIsOn());
  AdvanceTo(1450U); assert(!BuzzerIsOn());

  BuzzerTest_ContinuousAlarm();
  assert(BuzzerIsOn());
  BuzzerTest_Stop();
  assert(BuzzerIsOn());
  puts("buzzer short-long fault pattern tests passed");
  return 0;
}
