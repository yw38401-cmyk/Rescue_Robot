#include "motor_pid_tuning.h"

#include "pid_controller.h"
#include "tim.h"

#define MOTOR_PID_DEBOUNCE_MS 30U

typedef struct
{
  GPIO_PinState sampled;
  GPIO_PinState stable;
  uint32_t changed_ms;
} MotorPidButton;

volatile MotorPidTuningState g_motor_pid_state = MOTOR_PID_WAITING_START;
volatile uint32_t g_motor_pid_elapsed_ms = 0U;
volatile uint32_t g_motor_pid_sample_count = 0U;
volatile int32_t g_motor_pid_m3_encoder_total = 0;
volatile int32_t g_motor_pid_m4_encoder_total = 0;
volatile float g_motor_pid_m3_speed = 0.0f;
volatile float g_motor_pid_m4_speed = 0.0f;
volatile float g_motor_pid_m3_error = 0.0f;
volatile float g_motor_pid_m4_error = 0.0f;
volatile uint16_t g_motor_pid_m3_pwm = 0U;
volatile uint16_t g_motor_pid_m4_pwm = 0U;
volatile uint32_t g_motor_pid_m3_invalid_transitions = 0U;
volatile MotorPidLogSample g_motor_pid_log[MOTOR_PID_LOG_CAPACITY];
volatile uint16_t g_motor_pid_log_count = 0U;
volatile float g_motor_pid_target = MOTOR_PID_TARGET_COUNTS_PER_SAMPLE;
volatile float g_motor_pid_m3_target = MOTOR_PID_TARGET_COUNTS_PER_SAMPLE;
volatile float g_motor_pid_m4_target = MOTOR_PID_TARGET_COUNTS_PER_SAMPLE;
volatile float g_motor_pid_feedforward_pwm = MOTOR_PID_FEEDFORWARD_PWM;
volatile float g_motor_pid_kp = MOTOR_PID_KP;
volatile float g_motor_pid_ki = MOTOR_PID_KI;
volatile float g_motor_pid_kd = MOTOR_PID_KD;

static MotorPidButton s_start_button;
static PidController s_m3_pid;
static PidController s_m4_pid;
static uint32_t s_run_started_ms;
static uint32_t s_last_sample_ms;
static uint32_t s_stall_window_started_ms;
static int32_t s_m3_forward_counts_in_window;
static int32_t s_m4_forward_counts_in_window;
static int32_t s_previous_m3_total;
static uint16_t s_previous_m4_counter;
static volatile uint8_t s_previous_m3_ab_state;
static volatile bool s_m3_encoder_ready;

static int16_t MotorPid_SpeedToLogValue(float speed)
{
  float scaled = speed * 100.0f;

  if (scaled > 32767.0f)
  {
    return 32767;
  }
  if (scaled < -32768.0f)
  {
    return -32768;
  }
  return (int16_t)scaled;
}

static int32_t MotorPid_MinimumForwardCounts(float target)
{
  float expected_counts;
  float minimum_counts_float;
  int32_t minimum_counts;

  expected_counts = target *
                    ((float)MOTOR_PID_STALL_TIMEOUT_MS /
                     (float)MOTOR_PID_SAMPLE_TIME_MS);
  minimum_counts_float = expected_counts *
                         (float)MOTOR_PID_STALL_MIN_PROGRESS_PERCENT /
                         100.0f;
  minimum_counts = (int32_t)minimum_counts_float;
  if ((float)minimum_counts < minimum_counts_float)
  {
    minimum_counts++;
  }
  if (minimum_counts < 1)
  {
    minimum_counts = 1;
  }
  return minimum_counts;
}

static uint8_t MotorPid_ReadM3EncoderState(void)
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

static int8_t MotorPid_DecodeM3Transition(uint8_t previous,
                                          uint8_t current)
{
  /* 方向B的合法顺序0->2->3->1->0记为正；方向A记为负。 */
  if (((previous == 0U) && (current == 2U)) ||
      ((previous == 2U) && (current == 3U)) ||
      ((previous == 3U) && (current == 1U)) ||
      ((previous == 1U) && (current == 0U)))
  {
    return 1;
  }
  if (((previous == 0U) && (current == 1U)) ||
      ((previous == 1U) && (current == 3U)) ||
      ((previous == 3U) && (current == 2U)) ||
      ((previous == 2U) && (current == 0U)))
  {
    return -1;
  }
  return 0;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  uint8_t current_state;
  int8_t delta;

  if ((GPIO_Pin != ENC3_A_Pin) && (GPIO_Pin != ENC3_B_Pin))
  {
    return;
  }
  if (!s_m3_encoder_ready)
  {
    return;
  }

  current_state = MotorPid_ReadM3EncoderState();
  if (current_state == s_previous_m3_ab_state)
  {
    return;
  }

  delta = MotorPid_DecodeM3Transition(s_previous_m3_ab_state,
                                      current_state);
  if (delta == 0)
  {
    g_motor_pid_m3_invalid_transitions++;
  }
  else
  {
    g_motor_pid_m3_encoder_total += delta;
  }
  s_previous_m3_ab_state = current_state;
}

static uint16_t MotorPid_LimitPwm(float requested_pwm)
{
  if (requested_pwm <= 0.0f)
  {
    return 0U;
  }
  if (requested_pwm >= (float)MOTOR_PID_MAX_PWM_COUNTS)
  {
    return MOTOR_PID_MAX_PWM_COUNTS;
  }
  return (uint16_t)(requested_pwm + 0.5f);
}

static void MotorPid_SetM3(uint16_t pwm)
{
  if (pwm == 0U)
  {
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  }
  else
  {
    /* M3左轮方向B：IN1低、IN2高。 */
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_SET);
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm);
  g_motor_pid_m3_pwm = pwm;
}

static void MotorPid_SetM4(uint16_t pwm)
{
  if (pwm == 0U)
  {
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
  }
  else
  {
    /* M4右轮方向A：IN1高、IN2低。 */
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
  }
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pwm);
  g_motor_pid_m4_pwm = pwm;
}

static void MotorPid_StopOutputs(void)
{
  MotorPid_SetM3(0U);
  MotorPid_SetM4(0U);
  PidController_Reset(&s_m3_pid);
  PidController_Reset(&s_m4_pid);
}

void MotorPidTuning_EmergencyStop(void)
{
  MotorPid_StopOutputs();
  if ((g_motor_pid_state != MOTOR_PID_STALL_FAULT) &&
      (g_motor_pid_state != MOTOR_PID_INIT_FAULT))
  {
    g_motor_pid_state = MOTOR_PID_ABORTED;
  }
}

static bool MotorPid_StartPressedEdge(uint32_t now)
{
  GPIO_PinState sample = HAL_GPIO_ReadPin(KEY_START_GPIO_Port,
                                          KEY_START_Pin);

  if (sample != s_start_button.sampled)
  {
    s_start_button.sampled = sample;
    s_start_button.changed_ms = now;
  }
  if ((s_start_button.stable != s_start_button.sampled) &&
      ((uint32_t)(now - s_start_button.changed_ms) >=
       MOTOR_PID_DEBOUNCE_MS))
  {
    s_start_button.stable = s_start_button.sampled;
    return s_start_button.stable == GPIO_PIN_RESET;
  }
  return false;
}

static bool MotorPid_SafetyButtonPressed(void)
{
  bool red_pressed;
  bool blue_pressed;

  red_pressed = HAL_GPIO_ReadPin(KEY_RED_GPIO_Port,
                                 KEY_RED_Pin) == GPIO_PIN_RESET;
  blue_pressed = HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port,
                                  KEY_BLUE_Pin) == GPIO_PIN_RESET;
  return red_pressed || blue_pressed;
}

static void MotorPid_Start(uint32_t now)
{
  PidController_Init(&s_m3_pid,
                     g_motor_pid_kp, g_motor_pid_ki, g_motor_pid_kd,
                     -MOTOR_PID_INTEGRAL_LIMIT,
                     MOTOR_PID_INTEGRAL_LIMIT,
                     -MOTOR_PID_CORRECTION_LIMIT,
                     MOTOR_PID_CORRECTION_LIMIT);
  PidController_Init(&s_m4_pid,
                     g_motor_pid_kp, g_motor_pid_ki, g_motor_pid_kd,
                     -MOTOR_PID_INTEGRAL_LIMIT,
                     MOTOR_PID_INTEGRAL_LIMIT,
                     -MOTOR_PID_CORRECTION_LIMIT,
                     MOTOR_PID_CORRECTION_LIMIT);
  MotorPid_StopOutputs();
  s_run_started_ms = now;
  s_last_sample_ms = now;
  s_stall_window_started_ms = now;
  s_m3_forward_counts_in_window = 0;
  s_m4_forward_counts_in_window = 0;
  s_previous_m3_total = g_motor_pid_m3_encoder_total;
  s_previous_m4_counter = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  g_motor_pid_elapsed_ms = 0U;
  g_motor_pid_sample_count = 0U;
  g_motor_pid_log_count = 0U;
  g_motor_pid_m3_speed = 0.0f;
  g_motor_pid_m4_speed = 0.0f;
  g_motor_pid_m3_error = g_motor_pid_m3_target;
  g_motor_pid_m4_error = g_motor_pid_m4_target;
  MotorPid_SetM3(MotorPid_LimitPwm(g_motor_pid_feedforward_pwm));
  MotorPid_SetM4(MotorPid_LimitPwm(g_motor_pid_feedforward_pwm));
  g_motor_pid_state = MOTOR_PID_RUNNING;
}

static void MotorPid_UpdateControl(uint32_t now)
{
  uint32_t elapsed_ms;
  int32_t current_m3_total;
  uint16_t current_m4_counter;
  int32_t m3_delta;
  int16_t m4_raw_delta;
  float normalization;
  float correction;
  float requested_pwm;

  elapsed_ms = (uint32_t)(now - s_last_sample_ms);
  if (elapsed_ms < MOTOR_PID_SAMPLE_TIME_MS)
  {
    return;
  }
  s_last_sample_ms = now;

  current_m3_total = g_motor_pid_m3_encoder_total;
  current_m4_counter = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  m3_delta = current_m3_total - s_previous_m3_total;
  m4_raw_delta = (int16_t)(current_m4_counter - s_previous_m4_counter);
  s_previous_m3_total = current_m3_total;
  s_previous_m4_counter = current_m4_counter;
  g_motor_pid_m4_encoder_total += m4_raw_delta;

  normalization = (float)MOTOR_PID_SAMPLE_TIME_MS / (float)elapsed_ms;
  g_motor_pid_m3_speed = (float)m3_delta * normalization;
  /* M4方向A实测为负计数，取反后让两侧前进速度都为正数。 */
  g_motor_pid_m4_speed = (float)(-m4_raw_delta) * normalization;
  g_motor_pid_m3_error = g_motor_pid_m3_target -
                         g_motor_pid_m3_speed;
  g_motor_pid_m4_error = g_motor_pid_m4_target -
                         g_motor_pid_m4_speed;

  /* 只累计期望前进方向的计数，反向毛刺不能刷新堵转保护。 */
  if (m3_delta > 0)
  {
    s_m3_forward_counts_in_window += m3_delta;
  }
  if (m4_raw_delta < 0)
  {
    s_m4_forward_counts_in_window += -(int32_t)m4_raw_delta;
  }

  correction = PidController_Update(&s_m3_pid,
                                    g_motor_pid_m3_target,
                                    g_motor_pid_m3_speed,
                                    (float)elapsed_ms / 1000.0f);
  requested_pwm = g_motor_pid_feedforward_pwm + correction;
  MotorPid_SetM3(MotorPid_LimitPwm(requested_pwm));

  correction = PidController_Update(&s_m4_pid,
                                    g_motor_pid_m4_target,
                                    g_motor_pid_m4_speed,
                                    (float)elapsed_ms / 1000.0f);
  requested_pwm = g_motor_pid_feedforward_pwm + correction;
  MotorPid_SetM4(MotorPid_LimitPwm(requested_pwm));
  g_motor_pid_sample_count++;

  if (g_motor_pid_log_count < MOTOR_PID_LOG_CAPACITY)
  {
    uint16_t index = g_motor_pid_log_count;
    uint32_t run_elapsed_ms = (uint32_t)(now - s_run_started_ms);

    g_motor_pid_log[index].elapsed_ms = (uint16_t)run_elapsed_ms;
    g_motor_pid_log[index].m3_speed_x100 =
        MotorPid_SpeedToLogValue(g_motor_pid_m3_speed);
    g_motor_pid_log[index].m4_speed_x100 =
        MotorPid_SpeedToLogValue(g_motor_pid_m4_speed);
    g_motor_pid_log[index].m3_pwm = g_motor_pid_m3_pwm;
    g_motor_pid_log[index].m4_pwm = g_motor_pid_m4_pwm;
    g_motor_pid_log_count++;
  }
}

bool MotorPidTuning_Init(void)
{
  uint32_t now = HAL_GetTick();

  g_motor_pid_state = MOTOR_PID_WAITING_START;
  g_motor_pid_elapsed_ms = 0U;
  g_motor_pid_target = MOTOR_PID_TARGET_COUNTS_PER_SAMPLE;
  g_motor_pid_m3_target = MOTOR_PID_TARGET_COUNTS_PER_SAMPLE;
  g_motor_pid_m4_target = MOTOR_PID_TARGET_COUNTS_PER_SAMPLE;
  g_motor_pid_feedforward_pwm = MOTOR_PID_FEEDFORWARD_PWM;
  g_motor_pid_kp = MOTOR_PID_KP;
  g_motor_pid_ki = MOTOR_PID_KI;
  g_motor_pid_kd = MOTOR_PID_KD;
  MotorPid_StopOutputs();

  if ((htim3.Instance != TIM3) || (htim1.Instance != TIM1))
  {
    g_motor_pid_state = MOTOR_PID_INIT_FAULT;
    return false;
  }

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK)
  {
    g_motor_pid_state = MOTOR_PID_INIT_FAULT;
    return false;
  }
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)
  {
    g_motor_pid_state = MOTOR_PID_INIT_FAULT;
    MotorPid_StopOutputs();
    return false;
  }
  if (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK)
  {
    g_motor_pid_state = MOTOR_PID_INIT_FAULT;
    MotorPid_StopOutputs();
    return false;
  }

  PidController_Init(&s_m3_pid,
                     MOTOR_PID_KP, MOTOR_PID_KI, MOTOR_PID_KD,
                     -MOTOR_PID_INTEGRAL_LIMIT,
                     MOTOR_PID_INTEGRAL_LIMIT,
                     -MOTOR_PID_CORRECTION_LIMIT,
                     MOTOR_PID_CORRECTION_LIMIT);
  PidController_Init(&s_m4_pid,
                     MOTOR_PID_KP, MOTOR_PID_KI, MOTOR_PID_KD,
                     -MOTOR_PID_INTEGRAL_LIMIT,
                     MOTOR_PID_INTEGRAL_LIMIT,
                     -MOTOR_PID_CORRECTION_LIMIT,
                     MOTOR_PID_CORRECTION_LIMIT);

  s_m3_encoder_ready = false;
  s_previous_m3_ab_state = MotorPid_ReadM3EncoderState();
  __HAL_GPIO_EXTI_CLEAR_IT(ENC3_A_Pin | ENC3_B_Pin);
  g_motor_pid_m3_encoder_total = 0;
  g_motor_pid_m4_encoder_total = 0;
  g_motor_pid_m3_invalid_transitions = 0U;
  s_m3_encoder_ready = true;
  s_previous_m4_counter = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);

  s_start_button.sampled = HAL_GPIO_ReadPin(KEY_START_GPIO_Port,
                                            KEY_START_Pin);
  s_start_button.stable = s_start_button.sampled;
  s_start_button.changed_ms = now;
  return true;
}

bool MotorPidTuning_SetGains(float kp, float ki, float kd)
{
  if (g_motor_pid_state != MOTOR_PID_WAITING_START)
  {
    return false;
  }
  if ((kp < 0.0f) || (kp > 50.0f) ||
      (ki < 0.0f) || (ki > 50.0f) ||
      (kd < 0.0f) || (kd > 5.0f))
  {
    return false;
  }

  g_motor_pid_kp = kp;
  g_motor_pid_ki = ki;
  g_motor_pid_kd = kd;
  return true;
}

bool MotorPidTuning_SetTarget(float target_counts_per_sample,
                              float feedforward_pwm)
{
  return MotorPidTuning_SetWheelTargets(target_counts_per_sample,
                                        target_counts_per_sample,
                                        feedforward_pwm);
}

bool MotorPidTuning_SetWheelTargets(float m3_target_counts_per_sample,
                                    float m4_target_counts_per_sample,
                                    float feedforward_pwm)
{
  if (g_motor_pid_state != MOTOR_PID_WAITING_START)
  {
    return false;
  }
  if ((m3_target_counts_per_sample <= 0.0f) ||
      (m3_target_counts_per_sample > 20.0f) ||
      (m4_target_counts_per_sample <= 0.0f) ||
      (m4_target_counts_per_sample > 20.0f) ||
      (feedforward_pwm < 0.0f) ||
      (feedforward_pwm > (float)MOTOR_PID_MAX_PWM_COUNTS))
  {
    return false;
  }

  g_motor_pid_m3_target = m3_target_counts_per_sample;
  g_motor_pid_m4_target = m4_target_counts_per_sample;
  g_motor_pid_target = (m3_target_counts_per_sample +
                        m4_target_counts_per_sample) / 2.0f;
  g_motor_pid_feedforward_pwm = feedforward_pwm;
  return true;
}

bool MotorPidTuning_RequestRemoteStart(void)
{
  if (g_motor_pid_state != MOTOR_PID_WAITING_START)
  {
    return false;
  }
  if (MotorPid_SafetyButtonPressed())
  {
    return false;
  }
  if (HAL_GPIO_ReadPin(KEY_START_GPIO_Port,
                       KEY_START_Pin) == GPIO_PIN_RESET)
  {
    return false;
  }

  MotorPid_Start(HAL_GetTick());
  return true;
}

void MotorPidTuning_Task(void)
{
  uint32_t now = HAL_GetTick();
  bool start_edge = MotorPid_StartPressedEdge(now);

  if (MotorPid_SafetyButtonPressed())
  {
    MotorPidTuning_EmergencyStop();
    return;
  }

  if (g_motor_pid_state == MOTOR_PID_RUNNING)
  {
    if (start_edge)
    {
      MotorPidTuning_EmergencyStop();
      return;
    }

    g_motor_pid_elapsed_ms = (uint32_t)(now - s_run_started_ms);
    MotorPid_UpdateControl(now);

    if ((uint32_t)(now - s_stall_window_started_ms) >=
        MOTOR_PID_STALL_TIMEOUT_MS)
    {
      int32_t m3_minimum_counts =
          MotorPid_MinimumForwardCounts(g_motor_pid_m3_target);
      int32_t m4_minimum_counts =
          MotorPid_MinimumForwardCounts(g_motor_pid_m4_target);

      if ((s_m3_forward_counts_in_window < m3_minimum_counts) ||
          (s_m4_forward_counts_in_window < m4_minimum_counts))
      {
        MotorPid_StopOutputs();
        g_motor_pid_state = MOTOR_PID_STALL_FAULT;
        return;
      }
      s_stall_window_started_ms = now;
      s_m3_forward_counts_in_window = 0;
      s_m4_forward_counts_in_window = 0;
    }

    if (g_motor_pid_elapsed_ms >= MOTOR_PID_RUN_TIME_MS)
    {
      MotorPid_StopOutputs();
      g_motor_pid_elapsed_ms = MOTOR_PID_RUN_TIME_MS;
      g_motor_pid_state = MOTOR_PID_COMPLETE;
    }
    return;
  }

  if ((g_motor_pid_state == MOTOR_PID_WAITING_START) && start_edge)
  {
    MotorPid_Start(now);
  }
}
