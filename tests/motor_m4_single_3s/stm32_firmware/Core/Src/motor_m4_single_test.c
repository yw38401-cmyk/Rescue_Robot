#include "motor_m4_single_test.h"

#include "tim.h"

#define MOTOR_M4_SINGLE_ENCODER_SAMPLE_MS  10U

#if (MOTOR_M4_SINGLE_DIRECTION != 1) && (MOTOR_M4_SINGLE_DIRECTION != -1)
#error "MOTOR_M4_SINGLE_DIRECTION must be +1 or -1"
#endif

volatile MotorM4SingleState g_motor_m4_single_state =
    MOTOR_M4_SINGLE_WAITING_START;
volatile uint32_t g_motor_m4_single_elapsed_ms = 0U;
volatile int32_t g_motor_m4_single_encoder_total = 0;
volatile int32_t g_motor_m4_single_run_delta = 0;

static GPIO_PinState s_start_sampled;
static GPIO_PinState s_start_stable;
static uint32_t s_start_changed_ms;
static bool s_start_pressed_edge;
static uint32_t s_run_started_ms;
static uint32_t s_encoder_sample_ms;
static uint32_t s_last_encoder_motion_ms;
static uint16_t s_previous_encoder;
static int32_t s_run_start_encoder;
static int32_t s_observed_encoder;

static uint16_t MotorM4Single_LimitDuty(int16_t command)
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

  if (duty > MOTOR_M4_SINGLE_PWM_COUNTS)
  {
    duty = MOTOR_M4_SINGLE_PWM_COUNTS;
  }
  return duty;
}

static void MotorM4Single_SetM4(int16_t command)
{
  uint16_t duty = MotorM4Single_LimitDuty(command);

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

static void MotorM4Single_StopAllOutputs(void)
{
  /* 本测试只允许运行M4；其余电机PWM和方向也持续清零。 */
  if (htim2.Instance == TIM2)
  {
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
  }
  if (htim3.Instance == TIM3)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  }

  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  MotorM4Single_SetM4(0);
}

static void MotorM4Single_UpdateStartButton(uint32_t now)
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
       MOTOR_M4_SINGLE_DEBOUNCE_MS))
  {
    s_start_stable = s_start_sampled;
    s_start_pressed_edge = (s_start_stable == GPIO_PIN_RESET);
  }
}

static bool MotorM4Single_SafetyButtonPressed(void)
{
  bool red_pressed =
      HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin) == GPIO_PIN_RESET;
  bool blue_pressed =
      HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin) == GPIO_PIN_RESET;

  return red_pressed || blue_pressed;
}

static void MotorM4Single_UpdateEncoder(uint32_t now)
{
  uint16_t current_encoder;
  int16_t delta;

  if ((uint32_t)(now - s_encoder_sample_ms) <
      MOTOR_M4_SINGLE_ENCODER_SAMPLE_MS)
  {
    return;
  }

  s_encoder_sample_ms = now;
  current_encoder = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  delta = (int16_t)(current_encoder - s_previous_encoder);
  s_previous_encoder = current_encoder;
  g_motor_m4_single_encoder_total += delta;

  /* 运行中实时更新本次增量，便于UART终端直接观察编码器是否连续变化。 */
  if (g_motor_m4_single_state == MOTOR_M4_SINGLE_RUNNING)
  {
    g_motor_m4_single_run_delta =
        g_motor_m4_single_encoder_total - s_run_start_encoder;
  }

  if (g_motor_m4_single_encoder_total != s_observed_encoder)
  {
    s_observed_encoder = g_motor_m4_single_encoder_total;
    s_last_encoder_motion_ms = now;
  }
}

static void MotorM4Single_Finish(MotorM4SingleState next_state,
                                 uint32_t elapsed)
{
  MotorM4Single_StopAllOutputs();
  g_motor_m4_single_elapsed_ms = elapsed;
  g_motor_m4_single_run_delta =
      g_motor_m4_single_encoder_total - s_run_start_encoder;
  g_motor_m4_single_state = next_state;
}

static void MotorM4Single_Start(uint32_t now)
{
  MotorM4Single_StopAllOutputs();
  s_run_started_ms = now;
  s_last_encoder_motion_ms = now;
  s_run_start_encoder = g_motor_m4_single_encoder_total;
  s_observed_encoder = s_run_start_encoder;
  g_motor_m4_single_elapsed_ms = 0U;
  g_motor_m4_single_run_delta = 0;

  MotorM4Single_SetM4((int16_t)(MOTOR_M4_SINGLE_DIRECTION *
                                 (int16_t)MOTOR_M4_SINGLE_PWM_COUNTS));
  g_motor_m4_single_state = MOTOR_M4_SINGLE_RUNNING;
}

void MotorM4Single_EmergencyStop(void)
{
  MotorM4Single_StopAllOutputs();
  if ((g_motor_m4_single_state != MOTOR_M4_SINGLE_STALL_FAULT) &&
      (g_motor_m4_single_state != MOTOR_M4_SINGLE_INIT_FAULT))
  {
    g_motor_m4_single_state = MOTOR_M4_SINGLE_ABORTED;
  }
}

bool MotorM4Single_Init(void)
{
  uint32_t now = HAL_GetTick();
  GPIO_PinState start_state;

  g_motor_m4_single_state = MOTOR_M4_SINGLE_WAITING_START;
  g_motor_m4_single_elapsed_ms = 0U;
  g_motor_m4_single_encoder_total = 0;
  g_motor_m4_single_run_delta = 0;
  MotorM4Single_StopAllOutputs();

  if ((htim3.Instance != TIM3) || (htim1.Instance != TIM1))
  {
    g_motor_m4_single_state = MOTOR_M4_SINGLE_INIT_FAULT;
    return false;
  }

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)
  {
    g_motor_m4_single_state = MOTOR_M4_SINGLE_INIT_FAULT;
    MotorM4Single_StopAllOutputs();
    return false;
  }
  if (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK)
  {
    g_motor_m4_single_state = MOTOR_M4_SINGLE_INIT_FAULT;
    MotorM4Single_StopAllOutputs();
    return false;
  }

  s_previous_encoder = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  s_encoder_sample_ms = now;
  s_last_encoder_motion_ms = now;
  s_observed_encoder = 0;
  start_state = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  s_start_sampled = start_state;
  s_start_stable = start_state;
  s_start_changed_ms = now;
  s_start_pressed_edge = false;
  return true;
}

void MotorM4Single_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;

  MotorM4Single_UpdateStartButton(now);
  MotorM4Single_UpdateEncoder(now);

  if (MotorM4Single_SafetyButtonPressed())
  {
    MotorM4Single_EmergencyStop();
    return;
  }

  if (g_motor_m4_single_state == MOTOR_M4_SINGLE_RUNNING)
  {
    if (s_start_pressed_edge)
    {
      MotorM4Single_EmergencyStop();
      return;
    }

    elapsed = (uint32_t)(now - s_run_started_ms);
    g_motor_m4_single_elapsed_ms = elapsed;

    if ((elapsed >= MOTOR_M4_SINGLE_STALL_TIME_MS) &&
        ((uint32_t)(now - s_last_encoder_motion_ms) >=
         MOTOR_M4_SINGLE_STALL_TIME_MS))
    {
      MotorM4Single_Finish(MOTOR_M4_SINGLE_STALL_FAULT, elapsed);
      return;
    }

    if (elapsed >= MOTOR_M4_SINGLE_RUN_TIME_MS)
    {
      MotorM4Single_Finish(MOTOR_M4_SINGLE_COMPLETE,
                           MOTOR_M4_SINGLE_RUN_TIME_MS);
    }
    return;
  }

  if ((g_motor_m4_single_state == MOTOR_M4_SINGLE_WAITING_START) &&
      s_start_pressed_edge)
  {
    MotorM4Single_Start(now);
  }
}
