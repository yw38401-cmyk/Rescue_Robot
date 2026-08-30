#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "main.h"
#include "servo_controller.h"
#include "tim.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
uint32_t mock_tim6_instance;
TIM_HandleTypeDef htim6 = {TIM6, 0U, 0U, 0U};
static uint32_t mock_tick;
static GPIO_PinState box_output;
static GPIO_PinState camera_output;
static unsigned int timer_start_count;
static unsigned int timer_stop_count;

uint32_t HAL_GetTick(void) { return mock_tick; }

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  assert(port == GPIOC);
  if (pin == SERVO_1_Pin) { box_output = state; }
  if (pin == SERVO_2_Pin) { camera_output = state; }
}

HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *timer)
{
  assert(timer == &htim6);
  ++timer_start_count;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *timer)
{
  assert(timer == &htim6);
  ++timer_stop_count;
  return HAL_OK;
}

int main(void)
{
  ServoControllerStatus status;
  assert(ServoController_Init() == HAL_OK);
  assert(box_output == GPIO_PIN_RESET);
  assert(camera_output == GPIO_PIN_RESET);
  assert(!ServoController_SetCommand(1U, 1U, 1049, 100U));
  assert(!ServoController_SetCommand(1U, 1U, 1621, 100U));
  assert(ServoController_SetCommand(1U, 1U, 1350, 100U));
  assert(timer_start_count == 1U);
  assert(box_output == GPIO_PIN_SET);
  ServoController_OnTimerTick(&htim6);
  assert(box_output == GPIO_PIN_RESET);
  assert(camera_output == GPIO_PIN_RESET);

  assert(ServoController_SetCommand(1U, 1U, 1620, 600U));
  mock_tick = 100U;
  ServoController_Task();
  ServoController_GetStatus(&status);
  assert(status.box_current_ddeg == 1410);
  assert(status.box_target_ddeg == 1620);

  assert(ServoController_SetCommand(1U, 0U, 0, 0U));
  assert(timer_stop_count == 1U);
  assert(box_output == GPIO_PIN_RESET);
  ServoController_EmergencyStop();
  puts("servo_controller host tests passed");
  return 0;
}
