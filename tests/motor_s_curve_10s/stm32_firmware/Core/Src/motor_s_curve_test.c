#include "motor_s_curve_test.h"

#include "tim.h"

volatile MotorSCurveState g_motor_s_curve_state = MOTOR_S_CURVE_WAITING_START;
volatile MotorSCurvePhase g_motor_s_curve_phase = MOTOR_S_CURVE_PHASE_WAITING;
volatile uint32_t g_motor_s_curve_elapsed_ms;
volatile uint16_t g_motor_s_curve_left_pwm;
volatile uint16_t g_motor_s_curve_right_pwm;
volatile int32_t g_motor_s_curve_encoder[4];
volatile int32_t g_motor_s_curve_delta[4];
volatile uint32_t g_motor_s_curve_invalid_m1;
volatile uint32_t g_motor_s_curve_invalid_m3;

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
static GPIO_PinState s_start_sampled;
static GPIO_PinState s_start_stable;
static uint32_t s_start_changed_ms;
static bool s_start_pressed_edge;

static const int8_t s_quadrature_delta[16] =
{
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

static uint32_t AbsI32(int32_t value)
{
  uint32_t magnitude;

  if (value < 0)
  {
    magnitude = (uint32_t)(-(value + 1));
    magnitude++;
    return magnitude;
  }
  return (uint32_t)value;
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
                          &g_motor_s_curve_encoder[0],
                          &g_motor_s_curve_invalid_m1);
  }
  else if ((GPIO_Pin == ENC3_A_Pin) || (GPIO_Pin == ENC3_B_Pin))
  {
    DecodeSoftwareEncoder(&s_m3_previous_ab,
                          ReadAb(ENC3_A_GPIO_Port, ENC3_A_Pin, ENC3_B_Pin),
                          &g_motor_s_curve_encoder[2],
                          &g_motor_s_curve_invalid_m3);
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

  g_motor_s_curve_left_pwm = 0U;
  g_motor_s_curve_right_pwm = 0U;
}

static void SetAllForwardDirections(void)
{
  /* 已实测：左侧M1/M3使用方向A，右侧M2/M4使用方向B。 */
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);
}

static void SetForwardPwm(uint16_t left_pwm, uint16_t right_pwm)
{
  uint16_t previous_left_pwm = g_motor_s_curve_left_pwm;
  uint16_t previous_right_pwm = g_motor_s_curve_right_pwm;
  uint32_t now = HAL_GetTick();

  if (left_pwm > MOTOR_S_CURVE_OUTER_PWM_COUNTS)
  {
    left_pwm = MOTOR_S_CURVE_OUTER_PWM_COUNTS;
  }
  if (right_pwm > MOTOR_S_CURVE_OUTER_PWM_COUNTS)
  {
    right_pwm = MOTOR_S_CURVE_OUTER_PWM_COUNTS;
  }

  /*
   * 枢轴弯会主动停止内侧轮。某一侧从0重新启动时，重新开始该侧
   * 600 ms运动反馈计时，避免把正常的阶段切换误判为堵转。
   */
  if ((previous_left_pwm == 0U) && (left_pwm > 0U))
  {
    s_last_motion_ms[0] = now;
    s_last_motion_ms[2] = now;
  }
  if ((previous_right_pwm == 0U) && (right_pwm > 0U))
  {
    s_last_motion_ms[1] = now;
    s_last_motion_ms[3] = now;
  }

  SetAllForwardDirections();
  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, left_pwm);  /* M1左后 */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, left_pwm);  /* M3左前 */
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, right_pwm); /* M2右后 */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, right_pwm); /* M4右前 */
  g_motor_s_curve_left_pwm = left_pwm;
  g_motor_s_curve_right_pwm = right_pwm;
}

static void ApplyMotionPhase(uint32_t elapsed)
{
  uint16_t ramp_pwm;

  if (elapsed < MOTOR_S_CURVE_RAMP_TIME_MS)
  {
    ramp_pwm = (uint16_t)(((uint32_t)MOTOR_S_CURVE_STRAIGHT_PWM_COUNTS * elapsed) /
                          MOTOR_S_CURVE_RAMP_TIME_MS);
    g_motor_s_curve_phase = MOTOR_S_CURVE_PHASE_RAMP;
    SetForwardPwm(ramp_pwm, ramp_pwm);
  }
  else if (elapsed < MOTOR_S_CURVE_STRAIGHT_END_MS)
  {
    g_motor_s_curve_phase = MOTOR_S_CURVE_PHASE_STRAIGHT;
    SetForwardPwm(MOTOR_S_CURVE_STRAIGHT_PWM_COUNTS,
                  MOTOR_S_CURVE_STRAIGHT_PWM_COUNTS);
  }
  else if (elapsed < MOTOR_S_CURVE_LEFT_1_END_MS)
  {
    /* 左侧停止、右侧驱动，车辆绕左侧轮组明显向左枢轴转向。 */
    g_motor_s_curve_phase = MOTOR_S_CURVE_PHASE_LEFT;
    SetForwardPwm(MOTOR_S_CURVE_INNER_PWM_COUNTS,
                  MOTOR_S_CURVE_OUTER_PWM_COUNTS);
  }
  else if (elapsed < MOTOR_S_CURVE_RIGHT_1_END_MS)
  {
    g_motor_s_curve_phase = MOTOR_S_CURVE_PHASE_RIGHT;
    SetForwardPwm(MOTOR_S_CURVE_OUTER_PWM_COUNTS,
                  MOTOR_S_CURVE_INNER_PWM_COUNTS);
  }
  else if (elapsed < MOTOR_S_CURVE_LEFT_2_END_MS)
  {
    g_motor_s_curve_phase = MOTOR_S_CURVE_PHASE_LEFT;
    SetForwardPwm(MOTOR_S_CURVE_INNER_PWM_COUNTS,
                  MOTOR_S_CURVE_OUTER_PWM_COUNTS);
  }
  else
  {
    g_motor_s_curve_phase = MOTOR_S_CURVE_PHASE_RIGHT;
    SetForwardPwm(MOTOR_S_CURVE_OUTER_PWM_COUNTS,
                  MOTOR_S_CURVE_INNER_PWM_COUNTS);
  }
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
      ((uint32_t)(now - s_start_changed_ms) >= MOTOR_S_CURVE_DEBOUNCE_MS))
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
  bool red_pressed =
      HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin) == GPIO_PIN_RESET;
  bool blue_pressed =
      HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin) == GPIO_PIN_RESET;
  return red_pressed || blue_pressed;
}

static bool WheelIsCommandedToMove(unsigned int index)
{
  bool is_left_wheel = (index == 0U) || (index == 2U);

  if (is_left_wheel)
  {
    return g_motor_s_curve_left_pwm > 0U;
  }
  return g_motor_s_curve_right_pwm > 0U;
}

static void UpdateEncoders(uint32_t now)
{
  unsigned int index;

  if ((uint32_t)(now - s_encoder_sample_ms) >= MOTOR_S_CURVE_ENCODER_SAMPLE_MS)
  {
    uint16_t m2_counter = (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);
    uint16_t m4_counter = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    g_motor_s_curve_encoder[1] +=
        (int32_t)(int16_t)(m2_counter - s_m2_previous_counter);
    g_motor_s_curve_encoder[3] +=
        (int32_t)(int16_t)(m4_counter - s_m4_previous_counter);
    s_m2_previous_counter = m2_counter;
    s_m4_previous_counter = m4_counter;
    s_encoder_sample_ms = now;
  }

  for (index = 0U; index < 4U; index++)
  {
    if (g_motor_s_curve_state == MOTOR_S_CURVE_RUNNING)
    {
      g_motor_s_curve_delta[index] =
          g_motor_s_curve_encoder[index] - s_run_start[index];
    }
    if (g_motor_s_curve_encoder[index] != s_observed[index])
    {
      s_observed[index] = g_motor_s_curve_encoder[index];
      s_last_motion_ms[index] = now;
    }
  }
}

static void Finish(MotorSCurveState state, uint32_t elapsed)
{
  unsigned int index;
  StopAllOutputs();
  g_motor_s_curve_elapsed_ms = elapsed;
  g_motor_s_curve_phase = MOTOR_S_CURVE_PHASE_STOPPED;
  for (index = 0U; index < 4U; index++)
  {
    g_motor_s_curve_delta[index] =
        g_motor_s_curve_encoder[index] - s_run_start[index];
  }
  g_motor_s_curve_state = state;
}

static void Start(uint32_t now)
{
  unsigned int index;
  StopAllOutputs();
  s_run_started_ms = now;
  for (index = 0U; index < 4U; index++)
  {
    s_run_start[index] = g_motor_s_curve_encoder[index];
    s_observed[index] = s_run_start[index];
    s_last_motion_ms[index] = now;
    g_motor_s_curve_delta[index] = 0;
  }
  g_motor_s_curve_elapsed_ms = 0U;
  g_motor_s_curve_phase = MOTOR_S_CURVE_PHASE_RAMP;
  g_motor_s_curve_state = MOTOR_S_CURVE_RUNNING;
  ApplyMotionPhase(0U);
}

void MotorSCurve_EmergencyStop(void)
{
  StopAllOutputs();
  g_motor_s_curve_phase = MOTOR_S_CURVE_PHASE_STOPPED;
  if ((g_motor_s_curve_state != MOTOR_S_CURVE_M1_STALL) &&
      (g_motor_s_curve_state != MOTOR_S_CURVE_M2_STALL) &&
      (g_motor_s_curve_state != MOTOR_S_CURVE_M3_STALL) &&
      (g_motor_s_curve_state != MOTOR_S_CURVE_M4_STALL) &&
      (g_motor_s_curve_state != MOTOR_S_CURVE_INIT_FAULT))
  {
    g_motor_s_curve_state = MOTOR_S_CURVE_ABORTED;
  }
}

bool MotorSCurve_Init(void)
{
  uint32_t now = HAL_GetTick();
  unsigned int index;

  g_motor_s_curve_state = MOTOR_S_CURVE_WAITING_START;
  g_motor_s_curve_phase = MOTOR_S_CURVE_PHASE_WAITING;
  g_motor_s_curve_elapsed_ms = 0U;
  g_motor_s_curve_invalid_m1 = 0U;
  g_motor_s_curve_invalid_m3 = 0U;
  s_software_encoders_ready = false;
  for (index = 0U; index < 4U; index++)
  {
    g_motor_s_curve_encoder[index] = 0;
    g_motor_s_curve_delta[index] = 0;
    s_observed[index] = 0;
    s_last_motion_ms[index] = now;
  }
  StopAllOutputs();

  if ((htim5.Instance != TIM5) || (htim2.Instance != TIM2) ||
      (htim3.Instance != TIM3) || (htim8.Instance != TIM8) ||
      (htim1.Instance != TIM1))
  {
    g_motor_s_curve_state = MOTOR_S_CURVE_INIT_FAULT;
    return false;
  }
  if ((HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK) ||
      (HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL) != HAL_OK) ||
      (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK))
  {
    g_motor_s_curve_state = MOTOR_S_CURVE_INIT_FAULT;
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

void MotorSCurve_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;
  unsigned int index;
  static const MotorSCurveState stall_states[4] =
  {
    MOTOR_S_CURVE_M1_STALL,
    MOTOR_S_CURVE_M2_STALL,
    MOTOR_S_CURVE_M3_STALL,
    MOTOR_S_CURVE_M4_STALL
  };

  UpdateStartButton(now);
  UpdateEncoders(now);
  if (SafetyButtonPressed())
  {
    MotorSCurve_EmergencyStop();
    return;
  }

  if (g_motor_s_curve_state == MOTOR_S_CURVE_RUNNING)
  {
    if (s_start_pressed_edge)
    {
      MotorSCurve_EmergencyStop();
      return;
    }

    elapsed = (uint32_t)(now - s_run_started_ms);
    g_motor_s_curve_elapsed_ms = elapsed;

    if (elapsed >= MOTOR_S_CURVE_STALL_TIME_MS)
    {
      for (index = 0U; index < 4U; index++)
      {
        bool commanded_to_move = WheelIsCommandedToMove(index);
        bool too_few_counts =
            AbsI32(g_motor_s_curve_delta[index]) <
            MOTOR_S_CURVE_MIN_START_COUNTS;
        bool no_recent_motion =
            (uint32_t)(now - s_last_motion_ms[index]) >=
            MOTOR_S_CURVE_STALL_TIME_MS;
        if (commanded_to_move && (too_few_counts || no_recent_motion))
        {
          Finish(stall_states[index], elapsed);
          return;
        }
      }
    }

    if (elapsed >= MOTOR_S_CURVE_RUN_TIME_MS)
    {
      Finish(MOTOR_S_CURVE_COMPLETE, MOTOR_S_CURVE_RUN_TIME_MS);
      return;
    }

    ApplyMotionPhase(elapsed);
    return;
  }

  if ((g_motor_s_curve_state == MOTOR_S_CURVE_WAITING_START) &&
      s_start_pressed_edge)
  {
    Start(now);
  }
}
