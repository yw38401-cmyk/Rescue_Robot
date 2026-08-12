#include "motor_m1_m2_independent_test.h"

#include "tim.h"

volatile MotorPairState g_motor_pair_state = MOTOR_PAIR_WAITING_START;
volatile uint32_t g_motor_pair_elapsed_ms = 0U;
volatile int32_t g_motor_pair_m1_encoder = 0;
volatile int32_t g_motor_pair_m1_delta = 0;
volatile uint32_t g_motor_pair_m1_invalid = 0U;
volatile int32_t g_motor_pair_m2_encoder = 0;
volatile int32_t g_motor_pair_m2_delta = 0;

static GPIO_PinState s_start_sampled;
static GPIO_PinState s_start_stable;
static uint32_t s_start_changed_ms;
static bool s_start_pressed_edge;
static uint32_t s_run_started_ms;
static uint32_t s_m2_sample_ms;
static uint32_t s_m1_last_motion_ms;
static uint32_t s_m2_last_motion_ms;
static int32_t s_m1_run_start;
static int32_t s_m2_run_start;
static int32_t s_m1_observed;
static int32_t s_m2_observed;
static uint16_t s_m2_previous_counter;
static volatile uint8_t s_m1_previous_ab;
static volatile bool s_m1_encoder_ready;

static const int8_t s_quadrature_delta[16] =
{
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

static uint32_t MotorPair_AbsI32(int32_t value)
{
  if (value < 0)
  {
    return (uint32_t)(-value);
  }
  return (uint32_t)value;
}

static uint8_t MotorPair_ReadM1EncoderState(void)
{
  uint32_t idr = ENC1_A_GPIO_Port->IDR;
  uint8_t state = 0U;

  if ((idr & ENC1_A_Pin) != 0U)
  {
    state |= 2U;
  }
  if ((idr & ENC1_B_Pin) != 0U)
  {
    state |= 1U;
  }
  return state;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  uint8_t current_state;
  uint8_t transition;
  int8_t delta;

  if ((GPIO_Pin != ENC1_A_Pin) && (GPIO_Pin != ENC1_B_Pin))
  {
    return;
  }
  if (!s_m1_encoder_ready)
  {
    return;
  }

  current_state = MotorPair_ReadM1EncoderState();
  if (current_state == s_m1_previous_ab)
  {
    return;
  }

  transition = (uint8_t)((s_m1_previous_ab << 2) | current_state);
  delta = s_quadrature_delta[transition];
  if (delta == 0)
  {
    g_motor_pair_m1_invalid++;
  }
  else
  {
    g_motor_pair_m1_encoder += delta;
  }
  s_m1_previous_ab = current_state;
}

static void MotorPair_StopAllOutputs(void)
{
  if (htim5.Instance == TIM5)
  {
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, 0U);
  }
  if (htim2.Instance == TIM2)
  {
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
  }
  if (htim3.Instance == TIM3)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
  }

  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
}

static void MotorPair_SetForward(void)
{
  /* M1左后方向A：PA1高、PA2低。 */
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);

  /* M2右后方向B：PA3低、PA4高。 */
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_SET);

  __HAL_TIM_SET_COMPARE(&htim5,
                        TIM_CHANNEL_1,
                        MOTOR_PAIR_M1_PWM_COUNTS);
  __HAL_TIM_SET_COMPARE(&htim2,
                        TIM_CHANNEL_1,
                        MOTOR_PAIR_M2_PWM_COUNTS);
}

static void MotorPair_UpdateStartButton(uint32_t now)
{
  GPIO_PinState sample =
      HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);

  s_start_pressed_edge = false;
  if (sample != s_start_sampled)
  {
    s_start_sampled = sample;
    s_start_changed_ms = now;
  }

  if ((s_start_stable != s_start_sampled) &&
      ((uint32_t)(now - s_start_changed_ms) >= MOTOR_PAIR_DEBOUNCE_MS))
  {
    s_start_stable = s_start_sampled;
    if (s_start_stable == GPIO_PIN_RESET)
    {
      s_start_pressed_edge = true;
    }
  }
}

static bool MotorPair_SafetyButtonPressed(void)
{
  bool red_pressed =
      HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin) == GPIO_PIN_RESET;
  bool blue_pressed =
      HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin) == GPIO_PIN_RESET;

  return red_pressed || blue_pressed;
}

static void MotorPair_UpdateEncoders(uint32_t now)
{
  if ((uint32_t)(now - s_m2_sample_ms) >= MOTOR_PAIR_ENCODER_SAMPLE_MS)
  {
    uint16_t current_counter = (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);
    int16_t step = (int16_t)(current_counter - s_m2_previous_counter);

    s_m2_previous_counter = current_counter;
    g_motor_pair_m2_encoder += (int32_t)step;
    s_m2_sample_ms = now;
  }

  if (g_motor_pair_state == MOTOR_PAIR_RUNNING)
  {
    g_motor_pair_m1_delta = g_motor_pair_m1_encoder - s_m1_run_start;
    g_motor_pair_m2_delta = g_motor_pair_m2_encoder - s_m2_run_start;
  }

  if (g_motor_pair_m1_encoder != s_m1_observed)
  {
    s_m1_observed = g_motor_pair_m1_encoder;
    s_m1_last_motion_ms = now;
  }
  if (g_motor_pair_m2_encoder != s_m2_observed)
  {
    s_m2_observed = g_motor_pair_m2_encoder;
    s_m2_last_motion_ms = now;
  }
}

static void MotorPair_Finish(MotorPairState state, uint32_t elapsed)
{
  MotorPair_StopAllOutputs();
  g_motor_pair_elapsed_ms = elapsed;
  g_motor_pair_m1_delta = g_motor_pair_m1_encoder - s_m1_run_start;
  g_motor_pair_m2_delta = g_motor_pair_m2_encoder - s_m2_run_start;
  g_motor_pair_state = state;
}

static void MotorPair_Start(uint32_t now)
{
  MotorPair_StopAllOutputs();
  s_run_started_ms = now;
  s_m1_last_motion_ms = now;
  s_m2_last_motion_ms = now;
  s_m1_run_start = g_motor_pair_m1_encoder;
  s_m2_run_start = g_motor_pair_m2_encoder;
  s_m1_observed = s_m1_run_start;
  s_m2_observed = s_m2_run_start;
  g_motor_pair_elapsed_ms = 0U;
  g_motor_pair_m1_delta = 0;
  g_motor_pair_m2_delta = 0;
  MotorPair_SetForward();
  g_motor_pair_state = MOTOR_PAIR_RUNNING;
}

void MotorPair_EmergencyStop(void)
{
  MotorPair_StopAllOutputs();
  if ((g_motor_pair_state != MOTOR_PAIR_M1_STALL_FAULT) &&
      (g_motor_pair_state != MOTOR_PAIR_M2_STALL_FAULT) &&
      (g_motor_pair_state != MOTOR_PAIR_INIT_FAULT))
  {
    g_motor_pair_state = MOTOR_PAIR_ABORTED;
  }
}

bool MotorPair_Init(void)
{
  uint32_t now = HAL_GetTick();
  GPIO_PinState start_state;

  g_motor_pair_state = MOTOR_PAIR_WAITING_START;
  g_motor_pair_elapsed_ms = 0U;
  g_motor_pair_m1_encoder = 0;
  g_motor_pair_m1_delta = 0;
  g_motor_pair_m1_invalid = 0U;
  g_motor_pair_m2_encoder = 0;
  g_motor_pair_m2_delta = 0;
  s_m1_encoder_ready = false;
  MotorPair_StopAllOutputs();

  if ((htim5.Instance != TIM5) ||
      (htim2.Instance != TIM2) ||
      (htim3.Instance != TIM3) ||
      (htim8.Instance != TIM8))
  {
    g_motor_pair_state = MOTOR_PAIR_INIT_FAULT;
    return false;
  }

  if (HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1) != HAL_OK)
  {
    g_motor_pair_state = MOTOR_PAIR_INIT_FAULT;
    return false;
  }
  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
  {
    g_motor_pair_state = MOTOR_PAIR_INIT_FAULT;
    MotorPair_StopAllOutputs();
    return false;
  }
  if (HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL) != HAL_OK)
  {
    g_motor_pair_state = MOTOR_PAIR_INIT_FAULT;
    MotorPair_StopAllOutputs();
    return false;
  }

  __HAL_TIM_SET_COUNTER(&htim8, 0U);
  s_m2_previous_counter = 0U;
  s_m2_sample_ms = now;
  __HAL_GPIO_EXTI_CLEAR_IT(ENC1_A_Pin | ENC1_B_Pin);
  s_m1_previous_ab = MotorPair_ReadM1EncoderState();
  s_m1_encoder_ready = true;
  s_m1_observed = 0;
  s_m2_observed = 0;
  s_m1_last_motion_ms = now;
  s_m2_last_motion_ms = now;

  start_state = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  s_start_sampled = start_state;
  s_start_stable = start_state;
  s_start_changed_ms = now;
  s_start_pressed_edge = false;
  return true;
}

void MotorPair_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;

  MotorPair_UpdateStartButton(now);
  MotorPair_UpdateEncoders(now);

  if (MotorPair_SafetyButtonPressed())
  {
    MotorPair_EmergencyStop();
    return;
  }

  if (g_motor_pair_state == MOTOR_PAIR_RUNNING)
  {
    if (s_start_pressed_edge)
    {
      MotorPair_EmergencyStop();
      return;
    }

    elapsed = (uint32_t)(now - s_run_started_ms);
    g_motor_pair_elapsed_ms = elapsed;

    if ((elapsed >= MOTOR_PAIR_STALL_TIME_MS) &&
        (MotorPair_AbsI32(g_motor_pair_m1_delta) <
         MOTOR_PAIR_MIN_START_COUNTS))
    {
      MotorPair_Finish(MOTOR_PAIR_M1_STALL_FAULT, elapsed);
      return;
    }
    if ((elapsed >= MOTOR_PAIR_STALL_TIME_MS) &&
        (MotorPair_AbsI32(g_motor_pair_m2_delta) <
         MOTOR_PAIR_MIN_START_COUNTS))
    {
      MotorPair_Finish(MOTOR_PAIR_M2_STALL_FAULT, elapsed);
      return;
    }
    if ((elapsed >= MOTOR_PAIR_STALL_TIME_MS) &&
        ((uint32_t)(now - s_m1_last_motion_ms) >= MOTOR_PAIR_STALL_TIME_MS))
    {
      MotorPair_Finish(MOTOR_PAIR_M1_STALL_FAULT, elapsed);
      return;
    }
    if ((elapsed >= MOTOR_PAIR_STALL_TIME_MS) &&
        ((uint32_t)(now - s_m2_last_motion_ms) >= MOTOR_PAIR_STALL_TIME_MS))
    {
      MotorPair_Finish(MOTOR_PAIR_M2_STALL_FAULT, elapsed);
      return;
    }

    if (elapsed >= MOTOR_PAIR_RUN_TIME_MS)
    {
      MotorPair_Finish(MOTOR_PAIR_COMPLETE, MOTOR_PAIR_RUN_TIME_MS);
    }
    return;
  }

  if ((g_motor_pair_state == MOTOR_PAIR_WAITING_START) &&
      s_start_pressed_edge)
  {
    MotorPair_Start(now);
  }
}
