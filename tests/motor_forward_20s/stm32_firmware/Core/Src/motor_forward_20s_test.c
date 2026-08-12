#include "motor_forward_20s_test.h"

#include "tim.h"

#define MOTOR_FORWARD_20S_DEBOUNCE_MS          30U
#define MOTOR_FORWARD_20S_ENCODER_SAMPLE_MS    10U

#if (MOTOR_FORWARD_20S_M3_DIRECTION != 1) && \
    (MOTOR_FORWARD_20S_M3_DIRECTION != -1)
#error "MOTOR_FORWARD_20S_M3_DIRECTION must be +1 or -1"
#endif

#if (MOTOR_FORWARD_20S_M4_DIRECTION != 1) && \
    (MOTOR_FORWARD_20S_M4_DIRECTION != -1)
#error "MOTOR_FORWARD_20S_M4_DIRECTION must be +1 or -1"
#endif

typedef struct
{
  GPIO_PinState sampled;
  GPIO_PinState stable;
  uint32_t changed_ms;
} MotorForward20sButton;

volatile MotorForward20sState g_motor_forward_20s_state =
    MOTOR_FORWARD_20S_WAITING_CHECK;
volatile uint32_t g_motor_forward_20s_elapsed_ms = 0U;
volatile int32_t g_motor_forward_20s_m3_encoder_total = 0;
volatile int32_t g_motor_forward_20s_m4_encoder_total = 0;
volatile int32_t g_motor_forward_20s_last_m3_delta = 0;
volatile int32_t g_motor_forward_20s_last_m4_delta = 0;
volatile uint32_t g_motor_forward_20s_m3_invalid_transitions = 0U;

static MotorForward20sButton s_start_button;
static uint32_t s_run_started_ms;
static uint32_t s_encoder_sample_ms;
static uint32_t s_m3_last_motion_ms;
static uint32_t s_m4_last_motion_ms;
static uint16_t s_previous_m4_encoder;
static int32_t s_run_start_m3_total;
static int32_t s_run_start_m4_total;
static int32_t s_observed_m3_total;
static int32_t s_observed_m4_total;
static volatile uint8_t s_previous_m3_ab_state;
static volatile bool s_m3_encoder_ready;

static const int8_t s_m3_quadrature_delta[16] =
{
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

static uint8_t MotorForward20s_ReadM3EncoderState(void)
{
  uint32_t idr = ENC3_A_GPIO_Port->IDR;
  uint8_t state = 0U;

  if ((idr & ENC3_A_Pin) != 0U)
  {
    state |= 2U;
  }
  if ((idr & ENC3_B_Pin) != 0U)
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

  if ((GPIO_Pin != ENC3_A_Pin) && (GPIO_Pin != ENC3_B_Pin))
  {
    return;
  }
  if (!s_m3_encoder_ready)
  {
    return;
  }

  current_state = MotorForward20s_ReadM3EncoderState();
  if (current_state == s_previous_m3_ab_state)
  {
    return;
  }

  transition = (uint8_t)((s_previous_m3_ab_state << 2) | current_state);
  delta = s_m3_quadrature_delta[transition];
  if (delta == 0)
  {
    g_motor_forward_20s_m3_invalid_transitions++;
  }
  else
  {
    g_motor_forward_20s_m3_encoder_total += delta;
  }
  s_previous_m3_ab_state = current_state;
}

static uint16_t MotorForward20s_LimitDuty(int16_t command)
{
  uint16_t duty = (command < 0) ? (uint16_t)(-command) : (uint16_t)command;
  if (duty > MOTOR_FORWARD_20S_PWM_COUNTS)
  {
    duty = MOTOR_FORWARD_20S_PWM_COUNTS;
  }
  return duty;
}

static void MotorForward20s_SetM3(int16_t command)
{
  uint16_t duty = MotorForward20s_LimitDuty(command);

  if (command > 0)
  {
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  }
  else if (command < 0)
  {
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_SET);
  }
  else
  {
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  }

  if (htim3.Instance == TIM3)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, duty);
  }
}

static void MotorForward20s_SetM4(int16_t command)
{
  uint16_t duty = MotorForward20s_LimitDuty(command);

  if (command > 0)
  {
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
  }
  else if (command < 0)
  {
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);
  }
  else
  {
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
  }

  if (htim3.Instance == TIM3)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, duty);
  }
}

static void MotorForward20s_StopOutputs(void)
{
  MotorForward20s_SetM3(0);
  MotorForward20s_SetM4(0);
}

void MotorForward20s_EmergencyStop(void)
{
  MotorForward20s_StopOutputs();
  if ((g_motor_forward_20s_state != MOTOR_FORWARD_20S_STALL_FAULT) &&
      (g_motor_forward_20s_state != MOTOR_FORWARD_20S_DIRECTION_FAULT) &&
      (g_motor_forward_20s_state != MOTOR_FORWARD_20S_INIT_FAULT))
  {
    g_motor_forward_20s_state = MOTOR_FORWARD_20S_ABORTED;
  }
}

static bool MotorForward20s_StartPressedEdge(uint32_t now)
{
  GPIO_PinState sample = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);

  if (sample != s_start_button.sampled)
  {
    s_start_button.sampled = sample;
    s_start_button.changed_ms = now;
  }

  if ((s_start_button.stable != s_start_button.sampled) &&
      ((uint32_t)(now - s_start_button.changed_ms) >=
       MOTOR_FORWARD_20S_DEBOUNCE_MS))
  {
    s_start_button.stable = s_start_button.sampled;
    return s_start_button.stable == GPIO_PIN_RESET;
  }
  return false;
}

static bool MotorForward20s_SafetyButtonPressed(void)
{
  return (HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin) == GPIO_PIN_RESET) ||
         (HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin) == GPIO_PIN_RESET);
}

static void MotorForward20s_UpdateEncoders(uint32_t now)
{
  uint16_t current_m4;

  if ((uint32_t)(now - s_encoder_sample_ms) <
      MOTOR_FORWARD_20S_ENCODER_SAMPLE_MS)
  {
    return;
  }

  s_encoder_sample_ms = now;
  current_m4 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  g_motor_forward_20s_m4_encoder_total +=
      (int16_t)(current_m4 - s_previous_m4_encoder);
  s_previous_m4_encoder = current_m4;
}

static void MotorForward20s_ObserveMotion(uint32_t now)
{
  int32_t m3 = g_motor_forward_20s_m3_encoder_total;
  int32_t m4 = g_motor_forward_20s_m4_encoder_total;

  if (m3 != s_observed_m3_total)
  {
    s_observed_m3_total = m3;
    s_m3_last_motion_ms = now;
  }
  if (m4 != s_observed_m4_total)
  {
    s_observed_m4_total = m4;
    s_m4_last_motion_ms = now;
  }
}

static void MotorForward20s_StartMotion(MotorForward20sState state,
                                        uint32_t now)
{
  MotorForward20s_StopOutputs();
  s_run_started_ms = now;
  g_motor_forward_20s_elapsed_ms = 0U;
  s_run_start_m3_total = g_motor_forward_20s_m3_encoder_total;
  s_run_start_m4_total = g_motor_forward_20s_m4_encoder_total;
  s_observed_m3_total = s_run_start_m3_total;
  s_observed_m4_total = s_run_start_m4_total;
  s_m3_last_motion_ms = now;
  s_m4_last_motion_ms = now;
  g_motor_forward_20s_last_m3_delta = 0;
  g_motor_forward_20s_last_m4_delta = 0;

  MotorForward20s_SetM3((int16_t)(MOTOR_FORWARD_20S_M3_DIRECTION *
                                  (int16_t)MOTOR_FORWARD_20S_PWM_COUNTS));
  MotorForward20s_SetM4((int16_t)(MOTOR_FORWARD_20S_M4_DIRECTION *
                                  (int16_t)MOTOR_FORWARD_20S_PWM_COUNTS));
  g_motor_forward_20s_state = state;
}

static void MotorForward20s_FinishMotion(MotorForward20sState next_state,
                                         uint32_t elapsed)
{
  MotorForward20s_StopOutputs();
  g_motor_forward_20s_elapsed_ms = elapsed;
  g_motor_forward_20s_last_m3_delta =
      g_motor_forward_20s_m3_encoder_total - s_run_start_m3_total;
  g_motor_forward_20s_last_m4_delta =
      g_motor_forward_20s_m4_encoder_total - s_run_start_m4_total;
  g_motor_forward_20s_state = next_state;
}

static bool MotorForward20s_DirectionMatches(int32_t delta, int direction)
{
  /* 已实测：两路编码器都是方向A为负，方向B为正。 */
  return (direction > 0) ? (delta < 0) : (delta > 0);
}

static bool MotorForward20s_IsActive(void)
{
  return (g_motor_forward_20s_state == MOTOR_FORWARD_20S_CHECK_RUNNING) ||
         (g_motor_forward_20s_state == MOTOR_FORWARD_20S_RUNNING);
}

bool MotorForward20s_Init(void)
{
  uint32_t now = HAL_GetTick();

  g_motor_forward_20s_state = MOTOR_FORWARD_20S_WAITING_CHECK;
  g_motor_forward_20s_elapsed_ms = 0U;
  MotorForward20s_StopOutputs();

  if ((htim3.Instance != TIM3) || (htim1.Instance != TIM1))
  {
    g_motor_forward_20s_state = MOTOR_FORWARD_20S_INIT_FAULT;
    return false;
  }

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK)
  {
    g_motor_forward_20s_state = MOTOR_FORWARD_20S_INIT_FAULT;
    MotorForward20s_StopOutputs();
    return false;
  }
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)
  {
    g_motor_forward_20s_state = MOTOR_FORWARD_20S_INIT_FAULT;
    MotorForward20s_StopOutputs();
    return false;
  }
  if (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK)
  {
    g_motor_forward_20s_state = MOTOR_FORWARD_20S_INIT_FAULT;
    MotorForward20s_StopOutputs();
    return false;
  }

  s_m3_encoder_ready = false;
  s_previous_m3_ab_state = MotorForward20s_ReadM3EncoderState();
  __HAL_GPIO_EXTI_CLEAR_IT(ENC3_A_Pin | ENC3_B_Pin);
  g_motor_forward_20s_m3_encoder_total = 0;
  g_motor_forward_20s_m4_encoder_total = 0;
  g_motor_forward_20s_m3_invalid_transitions = 0U;
  s_m3_encoder_ready = true;

  s_previous_m4_encoder = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  s_encoder_sample_ms = now;
  s_start_button.sampled =
      HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  s_start_button.stable = s_start_button.sampled;
  s_start_button.changed_ms = now;
  return true;
}

void MotorForward20s_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;
  uint32_t limit;
  bool start_edge;

  MotorForward20s_UpdateEncoders(now);
  MotorForward20s_ObserveMotion(now);
  start_edge = MotorForward20s_StartPressedEdge(now);

  if (MotorForward20s_SafetyButtonPressed())
  {
    MotorForward20s_EmergencyStop();
    return;
  }

  if (MotorForward20s_IsActive())
  {
    if (start_edge)
    {
      MotorForward20s_EmergencyStop();
      return;
    }

    elapsed = (uint32_t)(now - s_run_started_ms);
    g_motor_forward_20s_elapsed_ms = elapsed;

    if ((elapsed >= MOTOR_FORWARD_20S_STALL_TIMEOUT_MS) &&
        (((uint32_t)(now - s_m3_last_motion_ms) >=
          MOTOR_FORWARD_20S_STALL_TIMEOUT_MS) ||
         ((uint32_t)(now - s_m4_last_motion_ms) >=
          MOTOR_FORWARD_20S_STALL_TIMEOUT_MS)))
    {
      MotorForward20s_FinishMotion(MOTOR_FORWARD_20S_STALL_FAULT, elapsed);
      return;
    }

    limit = (g_motor_forward_20s_state == MOTOR_FORWARD_20S_CHECK_RUNNING) ?
        MOTOR_FORWARD_20S_CHECK_TIME_MS : MOTOR_FORWARD_20S_RUN_TIME_MS;
    if (elapsed >= limit)
    {
      if (g_motor_forward_20s_state == MOTOR_FORWARD_20S_CHECK_RUNNING)
      {
        MotorForward20s_FinishMotion(MOTOR_FORWARD_20S_WAITING_CONFIRM,
                                     MOTOR_FORWARD_20S_CHECK_TIME_MS);
        if (!MotorForward20s_DirectionMatches(
                g_motor_forward_20s_last_m3_delta,
                MOTOR_FORWARD_20S_M3_DIRECTION) ||
            !MotorForward20s_DirectionMatches(
                g_motor_forward_20s_last_m4_delta,
                MOTOR_FORWARD_20S_M4_DIRECTION))
        {
          g_motor_forward_20s_state = MOTOR_FORWARD_20S_DIRECTION_FAULT;
        }
      }
      else
      {
        MotorForward20s_FinishMotion(MOTOR_FORWARD_20S_COMPLETE,
                                     MOTOR_FORWARD_20S_RUN_TIME_MS);
      }
    }
    return;
  }

  if ((g_motor_forward_20s_state == MOTOR_FORWARD_20S_WAITING_CHECK) &&
      start_edge)
  {
    MotorForward20s_StartMotion(MOTOR_FORWARD_20S_CHECK_RUNNING, now);
  }
  else if ((g_motor_forward_20s_state == MOTOR_FORWARD_20S_WAITING_CONFIRM) &&
           start_edge)
  {
    MotorForward20s_StartMotion(MOTOR_FORWARD_20S_RUNNING, now);
  }
}
