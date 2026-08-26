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

volatile uint16_t g_servo_box_pulse_us = SERVO_BOX_RESET_PULSE_US;
volatile uint16_t g_servo_camera_pulse_us = SERVO_CAMERA_RESET_PULSE_US;
volatile int32_t g_servo_box_nominal_angle_mdeg = 135000L;
volatile int32_t g_servo_camera_nominal_angle_mdeg = 135000L;
volatile uint8_t g_servo_test_enabled = 0U;
volatile uint8_t g_servo_test_locked = 0U;

static ServoTest_Button s_start_button;
static ServoTest_Button s_ccw_button;
static ServoTest_Button s_cw_button;

uint32_t ServoTest_PulseToAngleMilliDeg(uint16_t pulse_us)
{
  if (pulse_us <= SERVO_TEST_MIN_PULSE_US)
  {
    return 0U;
  }
  if (pulse_us >= SERVO_TEST_MAX_PULSE_US)
  {
    return 270000U;
  }

  /* (270000 mdeg / 2000 us) = 135 mdeg/us。 */
  return ((uint32_t)pulse_us - SERVO_TEST_MIN_PULSE_US) * 135U;
}

uint16_t ServoTest_AngleMilliDegToPulse(int32_t angle_mdeg)
{
  uint32_t positive_angle_mdeg;
  uint32_t pulse_offset_us;

  if (angle_mdeg <= SERVO_MIN_ANGLE_MDEG)
  {
    return SERVO_TEST_MIN_PULSE_US;
  }
  if (angle_mdeg >= SERVO_MAX_ANGLE_MDEG)
  {
    return SERVO_TEST_MAX_PULSE_US;
  }

  positive_angle_mdeg = (uint32_t)angle_mdeg;
  /* 四舍五入：270000 mdeg / 2000 us = 135 mdeg/us。 */
  pulse_offset_us = (positive_angle_mdeg + 67U) / 135U;
  return (uint16_t)(SERVO_TEST_MIN_PULSE_US + pulse_offset_us);
}

static void ServoTest_MoveCameraOneStep(int32_t button_direction)
{
  int32_t pulse_angle_direction;
  int32_t next_angle_mdeg;

#if SERVO_CAMERA_PB4_INCREASES_PULSE == 1U
  pulse_angle_direction = button_direction;
#elif SERVO_CAMERA_PB4_INCREASES_PULSE == 0U
  pulse_angle_direction = -button_direction;
#else
#error "SERVO_CAMERA_PB4_INCREASES_PULSE must be 0U or 1U"
#endif

  next_angle_mdeg = g_servo_camera_nominal_angle_mdeg +
                    pulse_angle_direction * SERVO_CAMERA_STEP_MDEG;
  if (next_angle_mdeg < SERVO_MIN_ANGLE_MDEG)
  {
    next_angle_mdeg = SERVO_MIN_ANGLE_MDEG;
  }
  else if (next_angle_mdeg > SERVO_MAX_ANGLE_MDEG)
  {
    next_angle_mdeg = SERVO_MAX_ANGLE_MDEG;
  }

  g_servo_camera_nominal_angle_mdeg = next_angle_mdeg;
  g_servo_camera_pulse_us =
      ServoTest_AngleMilliDegToPulse(next_angle_mdeg);
}

static void ServoTest_SetAllOutputsLow(void)
{
  SERVO_1_GPIO_Port->BSRR =
      ((uint32_t)(SERVO_1_Pin | SERVO_2_Pin) << 16U);
}

static void ServoTest_SetBothOutputsHigh(void)
{
  SERVO_1_GPIO_Port->BSRR = (uint32_t)(SERVO_1_Pin | SERVO_2_Pin);
}

static void ServoTest_SetBoxOutputLow(void)
{
  SERVO_1_GPIO_Port->BSRR = ((uint32_t)SERVO_1_Pin << 16U);
}

static void ServoTest_SetCameraOutputLow(void)
{
  SERVO_2_GPIO_Port->BSRR = ((uint32_t)SERVO_2_Pin << 16U);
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
  g_servo_box_pulse_us = SERVO_BOX_RESET_PULSE_US;
  g_servo_camera_pulse_us = SERVO_CAMERA_RESET_PULSE_US;
  g_servo_box_nominal_angle_mdeg =
      (int32_t)ServoTest_PulseToAngleMilliDeg(SERVO_BOX_RESET_PULSE_US);
  g_servo_camera_nominal_angle_mdeg =
      (int32_t)ServoTest_PulseToAngleMilliDeg(SERVO_CAMERA_RESET_PULSE_US);
  g_servo_test_enabled = 0U;
  g_servo_test_locked = 0U;

  ServoTest_ButtonInit(&s_start_button, KEY_START_GPIO_Port, KEY_START_Pin);
  ServoTest_ButtonInit(&s_ccw_button, KEY_RED_GPIO_Port, KEY_RED_Pin);
  ServoTest_ButtonInit(&s_cw_button, KEY_BLUE_GPIO_Port, KEY_BLUE_Pin);

  __HAL_TIM_SET_COUNTER(&htim5, 0U);
  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1,
                        SERVO_BOX_RESET_PULSE_US);
  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2,
                        SERVO_CAMERA_RESET_PULSE_US);
  if (HAL_TIM_Base_Start_IT(&htim5) != HAL_OK)
  {
    ServoTest_EmergencyStop();
    return HAL_ERROR;
  }

  /*
   * TIM5 CH1/CH2仅作为内部比较事件使用，PC0/PC1仍是普通GPIO。
   * 更新事件同时拉高两路；CH1拉低方框，CH2拉低云台。
   */
  __HAL_TIM_ENABLE_IT(&htim5, TIM_IT_CC1);
  __HAL_TIM_ENABLE_IT(&htim5, TIM_IT_CC2);
  return HAL_OK;
}

void ServoTest_Task(void)
{
  uint32_t now_ms = HAL_GetTick();

  ServoTest_ButtonUpdate(&s_start_button, now_ms);
  ServoTest_ButtonUpdate(&s_ccw_button, now_ms);
  ServoTest_ButtonUpdate(&s_cw_button, now_ms);

  /* PB4+PB5同时按住为立即锁止，不等待消抖。 */
  if ((HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin) == GPIO_PIN_RESET) &&
      (HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin) == GPIO_PIN_RESET))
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
    g_servo_box_pulse_us = SERVO_BOX_RESET_PULSE_US;
    g_servo_camera_pulse_us = SERVO_CAMERA_RESET_PULSE_US;
    g_servo_box_nominal_angle_mdeg =
        (int32_t)ServoTest_PulseToAngleMilliDeg(SERVO_BOX_RESET_PULSE_US);
    g_servo_camera_nominal_angle_mdeg =
        (int32_t)ServoTest_PulseToAngleMilliDeg(SERVO_CAMERA_RESET_PULSE_US);
    g_servo_test_enabled = 1U;
  }

  if ((g_servo_test_enabled != 0U) &&
      (s_ccw_button.pressed_event != 0U))
  {
    /* PB4只让PC1云台的逻辑角度增加5度；实物方向待首次单击记录。 */
    ServoTest_MoveCameraOneStep(1L);
  }

  if ((g_servo_test_enabled != 0U) &&
      (s_cw_button.pressed_event != 0U))
  {
    /* PB5只让PC1云台返回5度。 */
    ServoTest_MoveCameraOneStep(-1L);
  }
}

void ServoTest_EmergencyStop(void)
{
  g_servo_test_locked = 1U;
  g_servo_test_enabled = 0U;
  if (htim5.Instance == TIM5)
  {
    __HAL_TIM_DISABLE_IT(&htim5, TIM_IT_CC1);
    __HAL_TIM_DISABLE_IT(&htim5, TIM_IT_CC2);
    (void)HAL_TIM_Base_Stop_IT(&htim5);
  }
  ServoTest_SetAllOutputsLow();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  uint16_t box_pulse_us;
  uint16_t camera_pulse_us;

  if (htim->Instance != TIM5)
  {
    return;
  }

  ServoTest_SetAllOutputsLow();
  if ((g_servo_test_enabled == 0U) || (g_servo_test_locked != 0U))
  {
    return;
  }

  box_pulse_us = g_servo_box_pulse_us;
  camera_pulse_us = g_servo_camera_pulse_us;

  if (box_pulse_us < SERVO_TEST_MIN_PULSE_US)
  {
    box_pulse_us = SERVO_TEST_MIN_PULSE_US;
  }
  else if (box_pulse_us > SERVO_TEST_MAX_PULSE_US)
  {
    box_pulse_us = SERVO_TEST_MAX_PULSE_US;
  }

  if (camera_pulse_us < SERVO_TEST_MIN_PULSE_US)
  {
    camera_pulse_us = SERVO_TEST_MIN_PULSE_US;
  }
  else if (camera_pulse_us > SERVO_TEST_MAX_PULSE_US)
  {
    camera_pulse_us = SERVO_TEST_MAX_PULSE_US;
  }

  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, box_pulse_us);
  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, camera_pulse_us);
  ServoTest_SetBothOutputsHigh();
}

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
  if ((htim->Instance == TIM5) &&
      (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1))
  {
    ServoTest_SetBoxOutputLow();
  }
  else if ((htim->Instance == TIM5) &&
           (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2))
  {
    ServoTest_SetCameraOutputLow();
  }
}
