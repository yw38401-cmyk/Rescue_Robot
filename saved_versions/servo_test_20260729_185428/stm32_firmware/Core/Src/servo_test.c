#include "servo_test.h"

#include "main.h"
#include "tim.h"

#define SERVO_FRAME_US              20000U
#define BUTTON_DEBOUNCE_MS             30U

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
  GPIO_PinState raw_state;
  GPIO_PinState stable_state;
  uint32_t raw_changed_ms;
  uint8_t pressed_event;
} ServoTest_Button;

volatile uint16_t g_servo_test_pulse_us = SERVO_TEST_CENTER_PULSE_US;
volatile uint8_t g_servo_test_enabled = 0U;
volatile uint8_t g_servo_test_locked = 0U;

static ServoTest_Button s_start_button;
static ServoTest_Button s_decrease_button;
static ServoTest_Button s_increase_button;

static void ServoTest_SetAllOutputsLow(void)
{
  SERVO_1_GPIO_Port->BSRR =
      ((uint32_t)(SERVO_1_Pin | SERVO_2_Pin) << 16U);
}

static void ServoTest_SetSelectedOutputHigh(void)
{
#if SERVO_TEST_OUTPUT == 1U
  SERVO_1_GPIO_Port->BSRR = (uint32_t)SERVO_1_Pin;
#elif SERVO_TEST_OUTPUT == 2U
  SERVO_2_GPIO_Port->BSRR = (uint32_t)SERVO_2_Pin;
#else
#error "SERVO_TEST_OUTPUT must be 1U (PC0) or 2U (PC1)"
#endif
}

static void ServoTest_ButtonInit(ServoTest_Button *button,
                                 GPIO_TypeDef *port,
                                 uint16_t pin)
{
  GPIO_PinState state = HAL_GPIO_ReadPin(port, pin);

  button->port = port;
  button->pin = pin;
  button->raw_state = state;
  button->stable_state = state;
  button->raw_changed_ms = HAL_GetTick();
  button->pressed_event = 0U;
}

static void ServoTest_ButtonUpdate(ServoTest_Button *button, uint32_t now_ms)
{
  GPIO_PinState raw_state = HAL_GPIO_ReadPin(button->port, button->pin);

  button->pressed_event = 0U;
  if (raw_state != button->raw_state)
  {
    button->raw_state = raw_state;
    button->raw_changed_ms = now_ms;
  }

  if ((button->stable_state != button->raw_state) &&
      ((uint32_t)(now_ms - button->raw_changed_ms) >= BUTTON_DEBOUNCE_MS))
  {
    button->stable_state = button->raw_state;
    if (button->stable_state == GPIO_PIN_RESET)
    {
      button->pressed_event = 1U;
    }
  }
}

HAL_StatusTypeDef ServoTest_Init(void)
{
  ServoTest_SetAllOutputsLow();
  g_servo_test_pulse_us = SERVO_TEST_CENTER_PULSE_US;
  g_servo_test_enabled = 0U;
  g_servo_test_locked = 0U;

  ServoTest_ButtonInit(&s_start_button, KEY_START_GPIO_Port, KEY_START_Pin);
  ServoTest_ButtonInit(&s_decrease_button, KEY_RED_GPIO_Port, KEY_RED_Pin);
  ServoTest_ButtonInit(&s_increase_button, KEY_BLUE_GPIO_Port, KEY_BLUE_Pin);

  __HAL_TIM_SET_COUNTER(&htim5, 0U);
  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1,
                        SERVO_TEST_CENTER_PULSE_US);
  if (HAL_TIM_Base_Start_IT(&htim5) != HAL_OK)
  {
    ServoTest_EmergencyStop();
    return HAL_ERROR;
  }

  /*
   * TIM5 CH1 仅作为内部比较事件使用，PC0/PC1 仍是普通 GPIO。
   * 每帧只有一次更新中断和一次比较中断，避免 100 kHz HAL 中断负担。
   */
  __HAL_TIM_ENABLE_IT(&htim5, TIM_IT_CC1);
  return HAL_OK;
}

void ServoTest_Task(void)
{
  uint32_t now_ms = HAL_GetTick();

  ServoTest_ButtonUpdate(&s_start_button, now_ms);
  ServoTest_ButtonUpdate(&s_decrease_button, now_ms);
  ServoTest_ButtonUpdate(&s_increase_button, now_ms);

  if ((s_decrease_button.stable_state == GPIO_PIN_RESET) &&
      (s_increase_button.stable_state == GPIO_PIN_RESET))
  {
    g_servo_test_locked = 1U;
    g_servo_test_enabled = 0U;
    ServoTest_SetAllOutputsLow();
    return;
  }

  if (g_servo_test_locked != 0U)
  {
    g_servo_test_enabled = 0U;
    ServoTest_SetAllOutputsLow();
    return;
  }

  if (s_start_button.pressed_event != 0U)
  {
    g_servo_test_enabled = (g_servo_test_enabled == 0U) ? 1U : 0U;
    if (g_servo_test_enabled == 0U)
    {
      ServoTest_SetAllOutputsLow();
    }
  }

  if ((g_servo_test_enabled != 0U) &&
      (s_decrease_button.pressed_event != 0U) &&
      (g_servo_test_pulse_us > SERVO_TEST_MIN_PULSE_US))
  {
    g_servo_test_pulse_us =
        (uint16_t)(g_servo_test_pulse_us - SERVO_TEST_STEP_US);
  }

  if ((g_servo_test_enabled != 0U) &&
      (s_increase_button.pressed_event != 0U) &&
      (g_servo_test_pulse_us < SERVO_TEST_MAX_PULSE_US))
  {
    g_servo_test_pulse_us =
        (uint16_t)(g_servo_test_pulse_us + SERVO_TEST_STEP_US);
  }
}

void ServoTest_EmergencyStop(void)
{
  g_servo_test_locked = 1U;
  g_servo_test_enabled = 0U;
  if (htim5.Instance == TIM5)
  {
    __HAL_TIM_DISABLE_IT(&htim5, TIM_IT_CC1);
    (void)HAL_TIM_Base_Stop_IT(&htim5);
  }
  ServoTest_SetAllOutputsLow();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  uint16_t pulse_us;

  if (htim->Instance != TIM5)
  {
    return;
  }

  ServoTest_SetAllOutputsLow();
  if ((g_servo_test_enabled == 0U) || (g_servo_test_locked != 0U))
  {
    return;
  }

  pulse_us = g_servo_test_pulse_us;
  if (pulse_us < SERVO_TEST_MIN_PULSE_US)
  {
    pulse_us = SERVO_TEST_MIN_PULSE_US;
  }
  else if (pulse_us > SERVO_TEST_MAX_PULSE_US)
  {
    pulse_us = SERVO_TEST_MAX_PULSE_US;
  }

  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, pulse_us);
  ServoTest_SetSelectedOutputHigh();
}

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
  if ((htim->Instance == TIM5) &&
      (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1))
  {
    ServoTest_SetAllOutputsLow();
  }
}
