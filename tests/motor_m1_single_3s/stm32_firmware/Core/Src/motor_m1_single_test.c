#include "motor_m1_single_test.h"

#include "tim.h"

#if (MOTOR_M1_SINGLE_DIRECTION != 1) && (MOTOR_M1_SINGLE_DIRECTION != -1)
#error "MOTOR_M1_SINGLE_DIRECTION must be +1 or -1"
#endif

volatile MotorM1SingleState g_motor_m1_single_state =
    MOTOR_M1_SINGLE_WAITING_START;
volatile uint32_t g_motor_m1_single_elapsed_ms = 0U;
volatile int32_t g_motor_m1_single_encoder_total = 0;
volatile int32_t g_motor_m1_single_run_delta = 0;
volatile uint32_t g_motor_m1_single_invalid_transitions = 0U;

static GPIO_PinState s_start_sampled;
static GPIO_PinState s_start_stable;
static uint32_t s_start_changed_ms;
static bool s_start_pressed_edge;
static uint32_t s_run_started_ms;
static uint32_t s_last_encoder_motion_ms;
static int32_t s_run_start_encoder;
static int32_t s_observed_encoder;
static volatile uint8_t s_previous_m1_ab_state;
static volatile bool s_m1_encoder_ready;

static const int8_t s_m1_quadrature_delta[16] =
{
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

static uint8_t MotorM1Single_ReadEncoderState(void)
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

  current_state = MotorM1Single_ReadEncoderState();
  if (current_state == s_previous_m1_ab_state)
  {
    return;
  }

  transition = (uint8_t)((s_previous_m1_ab_state << 2) | current_state);
  delta = s_m1_quadrature_delta[transition];
  if (delta == 0)
  {
    g_motor_m1_single_invalid_transitions++;
  }
  else
  {
    g_motor_m1_single_encoder_total += delta;
  }
  s_previous_m1_ab_state = current_state;
}

static uint32_t MotorM1Single_AbsDelta(int32_t delta)
{
  if (delta < 0)
  {
    return (uint32_t)(-delta);
  }
  return (uint32_t)delta;
}

static uint16_t MotorM1Single_LimitDuty(int16_t command)
{
  uint16_t duty;

  if (command < 0)
  {
    duty = (uint16_t)(-command);
  }
  else
  {
    duty = (uint16_t)command;
  }

  if (duty > MOTOR_M1_SINGLE_PWM_COUNTS)
  {
    duty = MOTOR_M1_SINGLE_PWM_COUNTS;
  }
  return duty;
}

static void MotorM1Single_SetM1(int16_t command)
{
  uint16_t duty = MotorM1Single_LimitDuty(command);

  if (command > 0)
  {
    HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  }
  else if (command < 0)
  {
    HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_SET);
  }
  else
  {
    HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  }

  if (htim2.Instance == TIM2)
  {
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, duty);
  }
}

static void MotorM1Single_StopAllOutputs(void)
{
  /* 本测试只允许运行M1；其余电机PWM和方向也持续清零。 */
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
  MotorM1Single_SetM1(0);
}

static void MotorM1Single_UpdateStartButton(uint32_t now)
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
      ((uint32_t)(now - s_start_changed_ms) >=
       MOTOR_M1_SINGLE_DEBOUNCE_MS))
  {
    s_start_stable = s_start_sampled;
    s_start_pressed_edge = (s_start_stable == GPIO_PIN_RESET);
  }
}

static bool MotorM1Single_SafetyButtonPressed(void)
{
  bool red_pressed =
      HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin) == GPIO_PIN_RESET;
  bool blue_pressed =
      HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin) == GPIO_PIN_RESET;

  return red_pressed || blue_pressed;
}

static void MotorM1Single_UpdateEncoder(uint32_t now)
{
  int32_t current_total = g_motor_m1_single_encoder_total;

  /* 运行中实时更新本次增量，便于UART终端直接观察编码器是否连续变化。 */
  if (g_motor_m1_single_state == MOTOR_M1_SINGLE_RUNNING)
  {
    g_motor_m1_single_run_delta =
        current_total - s_run_start_encoder;
  }

  if (current_total != s_observed_encoder)
  {
    s_observed_encoder = current_total;
    s_last_encoder_motion_ms = now;
  }
}

static void MotorM1Single_Finish(MotorM1SingleState next_state,
                                 uint32_t elapsed)
{
  MotorM1Single_StopAllOutputs();
  g_motor_m1_single_elapsed_ms = elapsed;
  g_motor_m1_single_run_delta =
      g_motor_m1_single_encoder_total - s_run_start_encoder;
  g_motor_m1_single_state = next_state;
}

static void MotorM1Single_Start(uint32_t now)
{
  MotorM1Single_StopAllOutputs();
  s_run_started_ms = now;
  s_last_encoder_motion_ms = now;
  s_run_start_encoder = g_motor_m1_single_encoder_total;
  s_observed_encoder = s_run_start_encoder;
  g_motor_m1_single_elapsed_ms = 0U;
  g_motor_m1_single_run_delta = 0;

  MotorM1Single_SetM1((int16_t)(MOTOR_M1_SINGLE_DIRECTION *
                                 (int16_t)MOTOR_M1_SINGLE_PWM_COUNTS));
  g_motor_m1_single_state = MOTOR_M1_SINGLE_RUNNING;
}

void MotorM1Single_EmergencyStop(void)
{
  MotorM1Single_StopAllOutputs();
  if ((g_motor_m1_single_state != MOTOR_M1_SINGLE_STALL_FAULT) &&
      (g_motor_m1_single_state != MOTOR_M1_SINGLE_INIT_FAULT))
  {
    g_motor_m1_single_state = MOTOR_M1_SINGLE_ABORTED;
  }
}

bool MotorM1Single_Init(void)
{
  uint32_t now = HAL_GetTick();
  GPIO_PinState start_state;

  g_motor_m1_single_state = MOTOR_M1_SINGLE_WAITING_START;
  g_motor_m1_single_elapsed_ms = 0U;
  g_motor_m1_single_encoder_total = 0;
  g_motor_m1_single_run_delta = 0;
  g_motor_m1_single_invalid_transitions = 0U;
  s_m1_encoder_ready = false;
  MotorM1Single_StopAllOutputs();

  if (htim2.Instance != TIM2)
  {
    g_motor_m1_single_state = MOTOR_M1_SINGLE_INIT_FAULT;
    return false;
  }

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
  {
    g_motor_m1_single_state = MOTOR_M1_SINGLE_INIT_FAULT;
    MotorM1Single_StopAllOutputs();
    return false;
  }
  __HAL_GPIO_EXTI_CLEAR_IT(ENC1_A_Pin | ENC1_B_Pin);
  s_previous_m1_ab_state = MotorM1Single_ReadEncoderState();
  s_m1_encoder_ready = true;
  s_last_encoder_motion_ms = now;
  s_observed_encoder = 0;
  start_state = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  s_start_sampled = start_state;
  s_start_stable = start_state;
  s_start_changed_ms = now;
  s_start_pressed_edge = false;
  return true;
}

void MotorM1Single_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;

  MotorM1Single_UpdateStartButton(now);
  MotorM1Single_UpdateEncoder(now);

  if (MotorM1Single_SafetyButtonPressed())
  {
    MotorM1Single_EmergencyStop();
    return;
  }

  if (g_motor_m1_single_state == MOTOR_M1_SINGLE_RUNNING)
  {
    if (s_start_pressed_edge)
    {
      MotorM1Single_EmergencyStop();
      return;
    }

    elapsed = (uint32_t)(now - s_run_started_ms);
    g_motor_m1_single_elapsed_ms = elapsed;

    if ((elapsed >= MOTOR_M1_SINGLE_STALL_TIME_MS) &&
        (MotorM1Single_AbsDelta(g_motor_m1_single_run_delta) <
         MOTOR_M1_SINGLE_MIN_START_EDGES))
    {
      MotorM1Single_Finish(MOTOR_M1_SINGLE_STALL_FAULT, elapsed);
      return;
    }

    if ((elapsed >= MOTOR_M1_SINGLE_STALL_TIME_MS) &&
        ((uint32_t)(now - s_last_encoder_motion_ms) >=
         MOTOR_M1_SINGLE_STALL_TIME_MS))
    {
      MotorM1Single_Finish(MOTOR_M1_SINGLE_STALL_FAULT, elapsed);
      return;
    }

    if (elapsed >= MOTOR_M1_SINGLE_RUN_TIME_MS)
    {
      MotorM1Single_Finish(MOTOR_M1_SINGLE_COMPLETE,
                           MOTOR_M1_SINGLE_RUN_TIME_MS);
    }
    return;
  }

  if ((g_motor_m1_single_state == MOTOR_M1_SINGLE_WAITING_START) &&
      s_start_pressed_edge)
  {
    MotorM1Single_Start(now);
  }
}
