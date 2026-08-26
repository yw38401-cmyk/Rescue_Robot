#include "motor_four_wheel_test.h"

#include "tim.h"

volatile MotorFourState g_motor_four_state = MOTOR_FOUR_WAITING_START;
volatile uint32_t g_motor_four_elapsed_ms = 0U;
volatile uint16_t g_motor_four_command_pwm = 0U;
volatile uint32_t g_motor_four_distance_counts = 0U;
volatile int32_t g_motor_four_encoder[4] = {0, 0, 0, 0};
volatile int32_t g_motor_four_delta[4] = {0, 0, 0, 0};
volatile uint32_t g_motor_four_invalid_m1 = 0U;
volatile uint32_t g_motor_four_invalid_m3 = 0U;
#ifdef MOTOR_FOUR_PWM_SWEEP_65MM
volatile uint8_t g_motor_four_sweep_level = 0U;
volatile uint16_t g_motor_four_selected_pwm = 80U;
volatile uint32_t g_motor_four_selected_distance_counts = 4000U;

static const uint16_t s_sweep_pwm[MOTOR_FOUR_SWEEP_LEVEL_COUNT] =
{
  80U, 120U, 160U, 240U, 320U, 480U, 640U, 800U, 1049U
};

/*
 * 按65 mm轮首轮动态观测约4.94 counts/mm设置有界目标。
 * 目标只限制测试场地，不是冻结的距离标定值。
 */
static const uint32_t s_sweep_distance[MOTOR_FOUR_SWEEP_LEVEL_COUNT] =
{
  4000U, 4500U, 5000U, 6000U, 7000U, 8000U, 8500U, 9000U, 9000U
};
#endif

static GPIO_PinState s_start_sampled;
static GPIO_PinState s_start_stable;
static uint32_t s_start_changed_ms;
static bool s_start_pressed_edge;
static uint32_t s_run_started_ms;
static uint32_t s_encoder_sample_ms;
static uint32_t s_last_motion_ms[4];
static int32_t s_run_start[4];
static int32_t s_observed[4];
static uint16_t s_m2_previous_counter;
static uint16_t s_m4_previous_counter;
static volatile uint8_t s_m1_previous_ab;
static volatile uint8_t s_m3_previous_ab;
static volatile bool s_software_encoders_ready;

static const int8_t s_quadrature_delta[16] =
{
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

static uint32_t AbsI32(int32_t value)
{
  if (value < 0)
  {
    return (uint32_t)(-value);
  }
  return (uint32_t)value;
}

static uint32_t DistanceProgressCounts(void)
{
  uint32_t total = 0U;
  unsigned int index;

  for (index = 0U; index < 4U; index++)
  {
    total += AbsI32(g_motor_four_delta[index]);
  }
  return total / 4U;
}

static uint8_t ReadAb(GPIO_TypeDef *port, uint16_t pin_a, uint16_t pin_b)
{
  uint32_t idr = port->IDR;
  uint8_t state = 0U;

  if ((idr & pin_a) != 0U)
  {
    state |= 2U;
  }
  if ((idr & pin_b) != 0U)
  {
    state |= 1U;
  }
  return state;
}

static void DecodeSoftwareEncoder(volatile uint8_t *previous,
                                  uint8_t current,
                                  volatile int32_t *total,
                                  volatile uint32_t *invalid)
{
  uint8_t transition;
  int8_t step;

  if (current == *previous)
  {
    return;
  }

  transition = (uint8_t)((*previous << 2) | current);
  step = s_quadrature_delta[transition];
  if (step == 0)
  {
    (*invalid)++;
  }
  else
  {
    *total += step;
  }
  *previous = current;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (!s_software_encoders_ready)
  {
    return;
  }

  if ((GPIO_Pin == ENC1_A_Pin) || (GPIO_Pin == ENC1_B_Pin))
  {
    DecodeSoftwareEncoder(&s_m1_previous_ab,
                          ReadAb(ENC1_A_GPIO_Port, ENC1_A_Pin, ENC1_B_Pin),
                          &g_motor_four_encoder[0],
                          &g_motor_four_invalid_m1);
  }
  else if ((GPIO_Pin == ENC3_A_Pin) || (GPIO_Pin == ENC3_B_Pin))
  {
    DecodeSoftwareEncoder(&s_m3_previous_ab,
                          ReadAb(ENC3_A_GPIO_Port, ENC3_A_Pin, ENC3_B_Pin),
                          &g_motor_four_encoder[2],
                          &g_motor_four_invalid_m3);
  }
}

static void StopAllOutputs(void)
{
  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);

  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
  g_motor_four_command_pwm = 0U;
}

static void SetAllForward(uint16_t pwm)
{
  /* 左侧M1/M3方向A；右侧M2/M4方向B。 */
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);

  if (pwm > MOTOR_FOUR_PWM_COUNTS)
  {
    pwm = MOTOR_FOUR_PWM_COUNTS;
  }
  g_motor_four_command_pwm = pwm;
  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, pwm);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pwm);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pwm);
}

static uint16_t PwmForElapsed(uint32_t elapsed)
{
  uint32_t pwm;
#ifdef MOTOR_FOUR_PWM_SWEEP_65MM
  uint32_t remaining;
  uint32_t slowdown_pwm;
  uint16_t selected = g_motor_four_selected_pwm;

  if (elapsed >= MOTOR_FOUR_RAMP_TIME_MS)
  {
    pwm = selected;
  }
  else
  {
    pwm = ((uint32_t)selected * elapsed) / MOTOR_FOUR_RAMP_TIME_MS;
  }

  if (g_motor_four_distance_counts >= g_motor_four_selected_distance_counts)
  {
    return 0U;
  }
  remaining = g_motor_four_selected_distance_counts -
      g_motor_four_distance_counts;
  if (remaining < MOTOR_FOUR_SWEEP_SLOWDOWN_COUNTS)
  {
    slowdown_pwm = ((uint32_t)selected * remaining) /
        MOTOR_FOUR_SWEEP_SLOWDOWN_COUNTS;
    if (slowdown_pwm < MOTOR_FOUR_SWEEP_MIN_PWM)
    {
      slowdown_pwm = MOTOR_FOUR_SWEEP_MIN_PWM;
    }
    if (slowdown_pwm < pwm)
    {
      pwm = slowdown_pwm;
    }
  }
  return (uint16_t)pwm;
#else

  if (elapsed >= MOTOR_FOUR_RAMP_TIME_MS)
  {
    return MOTOR_FOUR_PWM_COUNTS;
  }

  pwm = ((uint32_t)MOTOR_FOUR_PWM_COUNTS * elapsed) /
        MOTOR_FOUR_RAMP_TIME_MS;
  return (uint16_t)pwm;
#endif
}

static void UpdateStartButton(uint32_t now)
{
  GPIO_PinState sample = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);

  s_start_pressed_edge = false;
  if (sample != s_start_sampled)
  {
    s_start_sampled = sample;
    s_start_changed_ms = now;
  }
  if ((s_start_stable != s_start_sampled) &&
      ((uint32_t)(now - s_start_changed_ms) >= MOTOR_FOUR_DEBOUNCE_MS))
  {
    s_start_stable = s_start_sampled;
    if (s_start_stable == GPIO_PIN_RESET)
    {
      s_start_pressed_edge = true;
    }
  }
}

static bool SafetyButtonPressed(void)
{
  bool red = HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin) == GPIO_PIN_RESET;
  bool blue = HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin) == GPIO_PIN_RESET;
  return red || blue;
}

static void UpdateEncoders(uint32_t now)
{
  unsigned int index;

  if ((uint32_t)(now - s_encoder_sample_ms) >= MOTOR_FOUR_ENCODER_SAMPLE_MS)
  {
    uint16_t m2_counter = (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);
    uint16_t m4_counter = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    g_motor_four_encoder[1] += (int32_t)(int16_t)(m2_counter - s_m2_previous_counter);
    g_motor_four_encoder[3] += (int32_t)(int16_t)(m4_counter - s_m4_previous_counter);
    s_m2_previous_counter = m2_counter;
    s_m4_previous_counter = m4_counter;
    s_encoder_sample_ms = now;
  }

  for (index = 0U; index < 4U; index++)
  {
    if (g_motor_four_state == MOTOR_FOUR_RUNNING)
    {
      g_motor_four_delta[index] = g_motor_four_encoder[index] - s_run_start[index];
    }
    if (g_motor_four_encoder[index] != s_observed[index])
    {
      s_observed[index] = g_motor_four_encoder[index];
      s_last_motion_ms[index] = now;
    }
  }
}

static void Finish(MotorFourState state, uint32_t elapsed)
{
  unsigned int index;
  StopAllOutputs();
  g_motor_four_elapsed_ms = elapsed;
  for (index = 0U; index < 4U; index++)
  {
    g_motor_four_delta[index] = g_motor_four_encoder[index] - s_run_start[index];
  }
#ifdef MOTOR_FOUR_PWM_SWEEP_65MM
  if ((state == MOTOR_FOUR_COMPLETE) &&
      ((uint32_t)g_motor_four_sweep_level + 1U < MOTOR_FOUR_SWEEP_LEVEL_COUNT))
  {
    g_motor_four_sweep_level++;
    g_motor_four_selected_pwm = s_sweep_pwm[g_motor_four_sweep_level];
    g_motor_four_selected_distance_counts =
        s_sweep_distance[g_motor_four_sweep_level];
    g_motor_four_state = MOTOR_FOUR_WAITING_NEXT;
    return;
  }
#endif
  g_motor_four_state = state;
}

static void Start(uint32_t now)
{
  unsigned int index;
  StopAllOutputs();
  s_run_started_ms = now;
  for (index = 0U; index < 4U; index++)
  {
    s_run_start[index] = g_motor_four_encoder[index];
    s_observed[index] = s_run_start[index];
    s_last_motion_ms[index] = now;
    g_motor_four_delta[index] = 0;
  }
  g_motor_four_elapsed_ms = 0U;
  g_motor_four_distance_counts = 0U;
  SetAllForward(0U);
  g_motor_four_state = MOTOR_FOUR_RUNNING;
}

void MotorFour_EmergencyStop(void)
{
  StopAllOutputs();
  if ((g_motor_four_state != MOTOR_FOUR_M1_STALL) &&
      (g_motor_four_state != MOTOR_FOUR_M2_STALL) &&
      (g_motor_four_state != MOTOR_FOUR_M3_STALL) &&
      (g_motor_four_state != MOTOR_FOUR_M4_STALL) &&
      (g_motor_four_state != MOTOR_FOUR_INIT_FAULT))
  {
    g_motor_four_state = MOTOR_FOUR_ABORTED;
  }
}

bool MotorFour_Init(void)
{
  uint32_t now = HAL_GetTick();
  unsigned int index;

  g_motor_four_state = MOTOR_FOUR_WAITING_START;
  g_motor_four_elapsed_ms = 0U;
  g_motor_four_command_pwm = 0U;
  g_motor_four_invalid_m1 = 0U;
  g_motor_four_invalid_m3 = 0U;
#ifdef MOTOR_FOUR_PWM_SWEEP_65MM
  g_motor_four_sweep_level = 0U;
  g_motor_four_selected_pwm = s_sweep_pwm[0];
  g_motor_four_selected_distance_counts = s_sweep_distance[0];
#endif
  s_software_encoders_ready = false;
  for (index = 0U; index < 4U; index++)
  {
    g_motor_four_encoder[index] = 0;
    g_motor_four_delta[index] = 0;
    s_observed[index] = 0;
    s_last_motion_ms[index] = now;
  }
  StopAllOutputs();

  if ((htim5.Instance != TIM5) || (htim2.Instance != TIM2) ||
      (htim3.Instance != TIM3) || (htim8.Instance != TIM8) ||
      (htim1.Instance != TIM1))
  {
    g_motor_four_state = MOTOR_FOUR_INIT_FAULT;
    return false;
  }
  if ((HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK) ||
      (HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL) != HAL_OK) ||
      (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK))
  {
    g_motor_four_state = MOTOR_FOUR_INIT_FAULT;
    StopAllOutputs();
    return false;
  }

  __HAL_TIM_SET_COUNTER(&htim8, 0U);
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  s_m2_previous_counter = 0U;
  s_m4_previous_counter = 0U;
  s_encoder_sample_ms = now;
  __HAL_GPIO_EXTI_CLEAR_IT(ENC1_A_Pin | ENC1_B_Pin);
  __HAL_GPIO_EXTI_CLEAR_IT(ENC3_A_Pin | ENC3_B_Pin);
  s_m1_previous_ab = ReadAb(ENC1_A_GPIO_Port, ENC1_A_Pin, ENC1_B_Pin);
  s_m3_previous_ab = ReadAb(ENC3_A_GPIO_Port, ENC3_A_Pin, ENC3_B_Pin);
  s_software_encoders_ready = true;

  s_start_sampled = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  s_start_stable = s_start_sampled;
  s_start_changed_ms = now;
  s_start_pressed_edge = false;
  return true;
}

void MotorFour_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;
  unsigned int index;
  static const MotorFourState stall_states[4] =
  {
    MOTOR_FOUR_M1_STALL,
    MOTOR_FOUR_M2_STALL,
    MOTOR_FOUR_M3_STALL,
    MOTOR_FOUR_M4_STALL
  };

  UpdateStartButton(now);
  UpdateEncoders(now);
  if (SafetyButtonPressed())
  {
    MotorFour_EmergencyStop();
    return;
  }

  if (g_motor_four_state == MOTOR_FOUR_RUNNING)
  {
    if (s_start_pressed_edge)
    {
      MotorFour_EmergencyStop();
      return;
    }
    elapsed = (uint32_t)(now - s_run_started_ms);
    g_motor_four_elapsed_ms = elapsed;
#ifdef MOTOR_FOUR_PWM_SWEEP_65MM
    /* 65 mm分档需要用本周期最新进度计算末段降PWM。 */
    g_motor_four_distance_counts = DistanceProgressCounts();
    SetAllForward(PwmForElapsed(elapsed));
#else
    SetAllForward(PwmForElapsed(elapsed));
    g_motor_four_distance_counts = DistanceProgressCounts();
#endif

#ifdef MOTOR_FOUR_PWM_SWEEP_65MM
    if (g_motor_four_distance_counts >= g_motor_four_selected_distance_counts)
#else
    if (g_motor_four_distance_counts >= MOTOR_FOUR_DISTANCE_TARGET_COUNTS)
#endif
    {
      Finish(MOTOR_FOUR_COMPLETE, elapsed);
      return;
    }

    if (elapsed >= MOTOR_FOUR_STALL_TIME_MS)
    {
      for (index = 0U; index < 4U; index++)
      {
        bool too_few_counts =
            AbsI32(g_motor_four_delta[index]) < MOTOR_FOUR_MIN_START_COUNTS;
        bool no_recent_motion =
            (uint32_t)(now - s_last_motion_ms[index]) >= MOTOR_FOUR_STALL_TIME_MS;
        if (too_few_counts || no_recent_motion)
        {
          Finish(stall_states[index], elapsed);
          return;
        }
      }
    }

    if (elapsed >= MOTOR_FOUR_RUN_TIMEOUT_MS)
    {
      Finish(MOTOR_FOUR_ABORTED, elapsed);
    }
    return;
  }

  if (((g_motor_four_state == MOTOR_FOUR_WAITING_START)
#ifdef MOTOR_FOUR_PWM_SWEEP_65MM
       || (g_motor_four_state == MOTOR_FOUR_WAITING_NEXT)
#endif
      ) &&
      s_start_pressed_edge)
  {
    Start(now);
  }
}
