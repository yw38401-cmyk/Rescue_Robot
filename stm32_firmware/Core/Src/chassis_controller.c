#include "chassis_controller.h"

#include "app_config.h"
#include "onboard_imu_test.h"
#include "pid_controller.h"
#include "tim.h"
#include "yaw_angle_controller.h"
#include "yaw_rate_controller.h"

/* 冻结参数均来自2026-08-18独立实车测试。 */
#define CHASSIS_SAMPLE_MS                    20U
#define CHASSIS_STALL_WINDOW_MS             600U
#define CHASSIS_MIN_PROGRESS_PERCENT        10U
#define CHASSIS_FEEDFORWARD_PWM              130.0f
#define CHASSIS_SPEED_KP                       2.0f
#define CHASSIS_SPEED_KI                       4.0f
#define CHASSIS_SPEED_KD                       0.0f
#define CHASSIS_SPEED_INTEGRAL_LIMIT         100.0f
#define CHASSIS_SPEED_CORRECTION_LIMIT       110.0f
#define CHASSIS_MAX_PWM                      240U
#define CHASSIS_MAX_TIMED_TARGET              40.0f
#define CHASSIS_MIN_ARC_BASE_TARGET           15.0f
#define CHASSIS_MAX_ARC_BASE_TARGET           30.0f
#define CHASSIS_MAX_PIVOT_OUTER_TARGET        50.0f
#define CHASSIS_MAX_TIMED_MS               10000U
#define CHASSIS_MAX_TURN_TIMEOUT_MS         90000U
#define CHASSIS_MAX_ARC_ANGLE_MDEG          180000L
#define CHASSIS_MAX_PIVOT_ANGLE_MDEG        360000L

static PidController speed_pid[CHASSIS_WHEEL_COUNT];
static YawRateController yaw_rate_controller;
static YawAngleController yaw_angle_controller;
static volatile int32_t encoder_count[CHASSIS_WHEEL_COUNT];
static volatile uint32_t invalid_m1;
static volatile uint32_t invalid_m3;
static volatile uint8_t m1_previous_ab;
static volatile uint8_t m3_previous_ab;
static volatile bool software_encoders_ready;
static uint16_t m2_counter;
static uint16_t m4_counter;
static int32_t previous_count[CHASSIS_WHEEL_COUNT];
static int32_t forward_progress[CHASSIS_WHEEL_COUNT];
static float target_count[CHASSIS_WHEEL_COUNT];
static uint16_t wheel_pwm[CHASSIS_WHEEL_COUNT];
static int32_t speed_x100[CHASSIS_WHEEL_COUNT];
static ChassisState chassis_state = CHASSIS_STATE_UNINITIALIZED;
static ChassisMode chassis_mode = CHASSIS_MODE_STOPPED;
static bool safety_permit;
static uint32_t run_started_ms;
static uint32_t last_control_ms;
static uint32_t stall_window_started_ms;
static uint32_t run_limit_ms;
static int32_t yaw_started_mdeg;
static int32_t relative_yaw_mdeg;
static int32_t target_yaw_mdeg;
static int32_t target_yaw_rate_mdps;
static int32_t filtered_yaw_rate_mdps;
static float arc_base_target;

/* 四轮顺序固定为M1左后、M2右后、M3左前、M4右前。 */
static const int8_t forward_sign[CHASSIS_WHEEL_COUNT] = {-1, 1, -1, 1};
static const int8_t quadrature_delta[16] =
{
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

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

static void DecodeEncoder(volatile uint8_t *previous,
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
  step = quadrature_delta[transition];
  if (step == 0)
  {
    ++(*invalid);
  }
  else
  {
    *total += step;
  }
  *previous = current;
}

void ChassisController_OnEncoderEdge(uint16_t pin)
{
  if (!software_encoders_ready)
  {
    return;
  }
  if ((pin == ENC1_A_Pin) || (pin == ENC1_B_Pin))
  {
    DecodeEncoder(&m1_previous_ab,
                  ReadAb(ENC1_A_GPIO_Port, ENC1_A_Pin, ENC1_B_Pin),
                  &encoder_count[0],
                  &invalid_m1);
  }
  else if ((pin == ENC3_A_Pin) || (pin == ENC3_B_Pin))
  {
    DecodeEncoder(&m3_previous_ab,
                  ReadAb(ENC3_A_GPIO_Port, ENC3_A_Pin, ENC3_B_Pin),
                  &encoder_count[2],
                  &invalid_m3);
  }
}

static uint16_t LimitPwm(float value)
{
  if (value <= 0.0f)
  {
    return 0U;
  }
  if (value >= (float)CHASSIS_MAX_PWM)
  {
    return CHASSIS_MAX_PWM;
  }
  return (uint16_t)(value + 0.5f);
}

static void WritePwm(unsigned int index, uint16_t pwm)
{
  static TIM_HandleTypeDef *const timer[CHASSIS_WHEEL_COUNT] =
      {&htim5, &htim2, &htim3, &htim3};
  static const uint32_t channel[CHASSIS_WHEEL_COUNT] =
      {TIM_CHANNEL_1, TIM_CHANNEL_1, TIM_CHANNEL_1, TIM_CHANNEL_4};

  /* Error_Handler可能在定时器初始化中途调用，空句柄只能更新软件状态。 */
  if (timer[index]->Instance != NULL)
  {
    __HAL_TIM_SET_COMPARE(timer[index], channel[index], pwm);
  }
  wheel_pwm[index] = pwm;
}

static void StopOutputs(void)
{
  unsigned int index;
  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    WritePwm(index, 0U);
    PidController_Reset(&speed_pid[index]);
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

static void SetForwardDirections(void)
{
  /* 实车确认：左侧M1/M3方向A，右侧M2/M4方向B均为整车前进。 */
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);
}

static void SetLeftRightTargets(float left, float right)
{
  target_count[0] = left;
  target_count[1] = right;
  target_count[2] = left;
  target_count[3] = right;
}

static void UpdateHardwareEncoders(void)
{
  uint16_t m2_now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);
  uint16_t m4_now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  encoder_count[1] += (int32_t)(int16_t)(m2_now - m2_counter);
  encoder_count[3] += (int32_t)(int16_t)(m4_now - m4_counter);
  m2_counter = m2_now;
  m4_counter = m4_now;
}

static void Finish(ChassisState state)
{
  StopOutputs();
  chassis_state = state;
  chassis_mode = CHASSIS_MODE_STOPPED;
  target_yaw_rate_mdps = 0L;
  SetLeftRightTargets(0.0f, 0.0f);
}

static void PrepareRun(uint32_t now)
{
  unsigned int index;

  StopOutputs();
  SetForwardDirections();
  __HAL_TIM_SET_COUNTER(&htim8, 0U);
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  m2_counter = 0U;
  m4_counter = 0U;
  encoder_count[1] = 0L;
  encoder_count[3] = 0L;
  yaw_started_mdeg = g_onboard_imu_test_yaw_mdeg;
  relative_yaw_mdeg = 0L;
  run_started_ms = now;
  last_control_ms = now;
  stall_window_started_ms = now;

  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    PidController_Init(&speed_pid[index],
                       CHASSIS_SPEED_KP,
                       CHASSIS_SPEED_KI,
                       CHASSIS_SPEED_KD,
                       -CHASSIS_SPEED_INTEGRAL_LIMIT,
                       CHASSIS_SPEED_INTEGRAL_LIMIT,
                       -CHASSIS_SPEED_CORRECTION_LIMIT,
                       CHASSIS_SPEED_CORRECTION_LIMIT);
    previous_count[index] = encoder_count[index];
    forward_progress[index] = 0L;
    speed_x100[index] = 0L;
    if (target_count[index] > 0.1f)
    {
      WritePwm(index, LimitPwm(CHASSIS_FEEDFORWARD_PWM));
    }
  }
  chassis_state = CHASSIS_STATE_RUNNING;
}

static bool CommandMayStart(void)
{
  if (!safety_permit)
  {
    return false;
  }
  if (g_onboard_imu_test_state != ONBOARD_IMU_TEST_READY)
  {
    return false;
  }
  if ((chassis_state == CHASSIS_STATE_UNINITIALIZED) ||
      (chassis_state == CHASSIS_STATE_INIT_FAULT) ||
      (chassis_state == CHASSIS_STATE_RUNNING))
  {
    return false;
  }
  return true;
}

bool ChassisController_StartTimedHeadingHold(float target_counts_per_sample,
                                             uint32_t duration_ms)
{
  uint32_t now = HAL_GetTick();
  if (!CommandMayStart() ||
      (target_counts_per_sample < 0.1f) ||
      (target_counts_per_sample > CHASSIS_MAX_TIMED_TARGET) ||
      (duration_ms < CHASSIS_SAMPLE_MS) ||
      (duration_ms > CHASSIS_MAX_TIMED_MS))
  {
    return false;
  }

  chassis_mode = CHASSIS_MODE_HEADING_HOLD_TIMED;
  run_limit_ms = duration_ms;
  arc_base_target = target_counts_per_sample;
  target_yaw_mdeg = 0L;
  SetLeftRightTargets(target_counts_per_sample, target_counts_per_sample);
  YawAngleController_Init(&yaw_angle_controller, 0L, 250L, 2.0f, 8000L);
  YawRateController_Init(&yaw_rate_controller,
                         0.0f, 0.0f, 2.0f, 1.0f,
                         3.0f, 2.0f, 15.0f, 0.2f);
  PrepareRun(now);
  return true;
}

bool ChassisController_StartRelativeArcTurn(float base_counts_per_sample,
                                            int32_t requested_yaw_mdeg,
                                            uint32_t timeout_ms)
{
  uint32_t now = HAL_GetTick();
  int32_t absolute_yaw = requested_yaw_mdeg;
  if (absolute_yaw < 0L)
  {
    absolute_yaw = -absolute_yaw;
  }
  if (!CommandMayStart() ||
      (base_counts_per_sample < CHASSIS_MIN_ARC_BASE_TARGET) ||
      (base_counts_per_sample > CHASSIS_MAX_ARC_BASE_TARGET) ||
      (absolute_yaw < 1000L) ||
      (absolute_yaw > CHASSIS_MAX_ARC_ANGLE_MDEG) ||
      (timeout_ms < CHASSIS_SAMPLE_MS) ||
      (timeout_ms > CHASSIS_MAX_TURN_TIMEOUT_MS))
  {
    return false;
  }

  chassis_mode = CHASSIS_MODE_RELATIVE_ARC_TURN;
  run_limit_ms = timeout_ms;
  arc_base_target = base_counts_per_sample;
  target_yaw_mdeg = requested_yaw_mdeg;
  SetLeftRightTargets(base_counts_per_sample, base_counts_per_sample);
  YawAngleController_Init(&yaw_angle_controller,
                          requested_yaw_mdeg, 1000L, 1.0f, 8000L);
  YawRateController_Init(&yaw_rate_controller,
                         0.0f, 0.0f, 2.0f, 1.0f,
                         3.0f, 2.0f, 15.0f, 0.2f);
  PrepareRun(now);
  return true;
}

bool ChassisController_StartRelativeSidePivot(int32_t requested_yaw_mdeg,
                                              uint32_t timeout_ms)
{
  uint32_t now = HAL_GetTick();
  int32_t absolute_yaw = requested_yaw_mdeg;
  if (absolute_yaw < 0L)
  {
    absolute_yaw = -absolute_yaw;
  }
  if (!CommandMayStart() ||
      (absolute_yaw < 1000L) ||
      (absolute_yaw > CHASSIS_MAX_PIVOT_ANGLE_MDEG) ||
      (timeout_ms < CHASSIS_SAMPLE_MS) ||
      (timeout_ms > CHASSIS_MAX_TURN_TIMEOUT_MS))
  {
    return false;
  }

  chassis_mode = CHASSIS_MODE_RELATIVE_SIDE_PIVOT;
  run_limit_ms = timeout_ms;
  arc_base_target = 0.0f;
  target_yaw_mdeg = requested_yaw_mdeg;
  SetLeftRightTargets(0.0f, 0.0f);
  YawAngleController_Init(&yaw_angle_controller,
                          requested_yaw_mdeg, 2000L, 1.5f, 45000L);
  YawRateController_Init(&yaw_rate_controller,
                         0.0f, 0.0f, 0.4f, 0.2f,
                         5.0f, 5.0f,
                         CHASSIS_MAX_PIVOT_OUTER_TARGET, 0.2f);
  PrepareRun(now);
  return true;
}

static void UpdateTargets(uint32_t dt_ms)
{
  int32_t requested_rate_mdps;
  float feedforward;
  float difference;

  relative_yaw_mdeg = g_onboard_imu_test_yaw_mdeg - yaw_started_mdeg;
  requested_rate_mdps = YawAngleController_Update(&yaw_angle_controller,
                                                   relative_yaw_mdeg);
  if (chassis_mode == CHASSIS_MODE_RELATIVE_SIDE_PIVOT)
  {
    feedforward = ((float)requested_rate_mdps / 1000.0f) * 1.11f;
  }
  else
  {
    feedforward = ((float)requested_rate_mdps / 1000.0f) * 1.5f;
  }
  YawRateController_SetTarget(&yaw_rate_controller,
                              (float)requested_rate_mdps / 1000.0f,
                              feedforward);
  difference = YawRateController_Update(&yaw_rate_controller,
                                        g_onboard_imu_test_yaw_rate_mdps,
                                        (float)dt_ms / 1000.0f);
  target_yaw_rate_mdps = requested_rate_mdps;
  filtered_yaw_rate_mdps =
      (int32_t)(yaw_rate_controller.filtered_rate_dps * 1000.0f);

  if (chassis_mode == CHASSIS_MODE_RELATIVE_SIDE_PIVOT)
  {
    float outer_target = difference;
    if (outer_target < 0.0f)
    {
      outer_target = -outer_target;
    }
    if (requested_rate_mdps >= 0L)
    {
      SetLeftRightTargets(0.0f, outer_target);
    }
    else
    {
      SetLeftRightTargets(outer_target, 0.0f);
    }
  }
  else
  {
    SetLeftRightTargets(arc_base_target - difference,
                        arc_base_target + difference);
  }
}

static void UpdateControl(uint32_t now)
{
  uint32_t dt_ms = (uint32_t)(now - last_control_ms);
  unsigned int index;

  if (dt_ms < CHASSIS_SAMPLE_MS)
  {
    return;
  }
  last_control_ms = now;
  UpdateHardwareEncoders();
  UpdateTargets(dt_ms);

  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    int32_t raw_delta = encoder_count[index] - previous_count[index];
    int32_t forward_delta = raw_delta * forward_sign[index];
    float speed = (float)forward_delta * (float)CHASSIS_SAMPLE_MS /
                  (float)dt_ms;
    float correction;

    previous_count[index] = encoder_count[index];
    speed_x100[index] = (int32_t)(speed * 100.0f);
    if (forward_delta > 0L)
    {
      forward_progress[index] += forward_delta;
    }
    if (target_count[index] <= 0.1f)
    {
      PidController_Reset(&speed_pid[index]);
      WritePwm(index, 0U);
      continue;
    }
    correction = PidController_Update(&speed_pid[index],
                                      target_count[index],
                                      speed,
                                      (float)dt_ms / 1000.0f);
    WritePwm(index, LimitPwm(CHASSIS_FEEDFORWARD_PWM + correction));
  }
}

static bool CheckStall(uint32_t now)
{
  static const ChassisState stall_state[CHASSIS_WHEEL_COUNT] =
  {
    CHASSIS_STATE_M1_STALL,
    CHASSIS_STATE_M2_STALL,
    CHASSIS_STATE_M3_STALL,
    CHASSIS_STATE_M4_STALL
  };
  unsigned int index;

  if ((uint32_t)(now - stall_window_started_ms) < CHASSIS_STALL_WINDOW_MS)
  {
    return false;
  }
  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    int32_t minimum_progress;
    if (target_count[index] <= 0.1f)
    {
      forward_progress[index] = 0L;
      continue;
    }
    minimum_progress = (int32_t)(target_count[index] *
        ((float)CHASSIS_STALL_WINDOW_MS / (float)CHASSIS_SAMPLE_MS) *
        (float)CHASSIS_MIN_PROGRESS_PERCENT / 100.0f);
    if (minimum_progress < 20L)
    {
      minimum_progress = 20L;
    }
    if (forward_progress[index] < minimum_progress)
    {
      Finish(stall_state[index]);
      return true;
    }
    forward_progress[index] = 0L;
  }
  stall_window_started_ms = now;
  return false;
}

HAL_StatusTypeDef ChassisController_Init(void)
{
  unsigned int index;

  safety_permit = false;
  software_encoders_ready = false;
  chassis_state = CHASSIS_STATE_UNINITIALIZED;
  chassis_mode = CHASSIS_MODE_STOPPED;
  invalid_m1 = 0U;
  invalid_m3 = 0U;
  SetLeftRightTargets(0.0f, 0.0f);
  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    encoder_count[index] = 0L;
    speed_x100[index] = 0L;
    wheel_pwm[index] = 0U;
    PidController_Init(&speed_pid[index],
                       CHASSIS_SPEED_KP, CHASSIS_SPEED_KI, CHASSIS_SPEED_KD,
                       -CHASSIS_SPEED_INTEGRAL_LIMIT,
                       CHASSIS_SPEED_INTEGRAL_LIMIT,
                       -CHASSIS_SPEED_CORRECTION_LIMIT,
                       CHASSIS_SPEED_CORRECTION_LIMIT);
  }
  StopOutputs();

  if ((htim5.Instance != TIM5) || (htim2.Instance != TIM2) ||
      (htim3.Instance != TIM3) || (htim8.Instance != TIM8) ||
      (htim1.Instance != TIM1))
  {
    chassis_state = CHASSIS_STATE_INIT_FAULT;
    return HAL_ERROR;
  }
  if ((HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK) ||
      (HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL) != HAL_OK) ||
      (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK))
  {
    chassis_state = CHASSIS_STATE_INIT_FAULT;
    StopOutputs();
    return HAL_ERROR;
  }

  __HAL_TIM_SET_COUNTER(&htim8, 0U);
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  m2_counter = 0U;
  m4_counter = 0U;
  __HAL_GPIO_EXTI_CLEAR_IT(ENC1_A_Pin | ENC1_B_Pin);
  __HAL_GPIO_EXTI_CLEAR_IT(ENC3_A_Pin | ENC3_B_Pin);
  m1_previous_ab = ReadAb(ENC1_A_GPIO_Port, ENC1_A_Pin, ENC1_B_Pin);
  m3_previous_ab = ReadAb(ENC3_A_GPIO_Port, ENC3_A_Pin, ENC3_B_Pin);
  software_encoders_ready = true;
  chassis_state = CHASSIS_STATE_IDLE;
  return HAL_OK;
}

void ChassisController_SetSafetyPermit(bool permitted)
{
  safety_permit = permitted;
  if (!permitted && (chassis_state == CHASSIS_STATE_RUNNING))
  {
    Finish(CHASSIS_STATE_ABORTED);
  }
}

void ChassisController_Task(void)
{
  uint32_t now;
  uint32_t elapsed;

  if (chassis_state != CHASSIS_STATE_RUNNING)
  {
    return;
  }
  if (!safety_permit)
  {
    Finish(CHASSIS_STATE_ABORTED);
    return;
  }
  if (g_onboard_imu_test_state != ONBOARD_IMU_TEST_READY)
  {
    Finish(CHASSIS_STATE_IMU_FAULT);
    return;
  }

  now = HAL_GetTick();
  elapsed = (uint32_t)(now - run_started_ms);
  UpdateControl(now);
  if (CheckStall(now))
  {
    return;
  }

  if ((chassis_mode != CHASSIS_MODE_HEADING_HOLD_TIMED) &&
      YawAngleController_IsComplete(&yaw_angle_controller,
                                    relative_yaw_mdeg))
  {
    Finish(CHASSIS_STATE_COMPLETE);
    return;
  }
  if (elapsed >= run_limit_ms)
  {
    if (chassis_mode == CHASSIS_MODE_HEADING_HOLD_TIMED)
    {
      Finish(CHASSIS_STATE_COMPLETE);
    }
    else
    {
      Finish(CHASSIS_STATE_MOTION_TIMEOUT);
    }
  }
}

void ChassisController_EmergencyStop(void)
{
  safety_permit = false;
  StopOutputs();
  if (chassis_state != CHASSIS_STATE_INIT_FAULT)
  {
    chassis_state = CHASSIS_STATE_ABORTED;
  }
  chassis_mode = CHASSIS_MODE_STOPPED;
  SetLeftRightTargets(0.0f, 0.0f);
}

void ChassisController_GetStatus(ChassisStatus *status)
{
  unsigned int index;
  if (status == NULL)
  {
    return;
  }
  status->state = chassis_state;
  status->mode = chassis_mode;
  status->elapsed_ms = (chassis_state == CHASSIS_STATE_RUNNING) ?
      (uint32_t)(HAL_GetTick() - run_started_ms) : 0U;
  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    status->encoder_count[index] = encoder_count[index];
    status->speed_x100[index] = speed_x100[index];
    status->pwm[index] = wheel_pwm[index];
  }
  status->left_target_x100 = (int32_t)(target_count[0] * 100.0f);
  status->right_target_x100 = (int32_t)(target_count[1] * 100.0f);
  status->relative_yaw_mdeg = relative_yaw_mdeg;
  status->target_yaw_mdeg = target_yaw_mdeg;
  status->target_yaw_rate_mdps = target_yaw_rate_mdps;
  status->filtered_yaw_rate_mdps = filtered_yaw_rate_mdps;
  status->invalid_m1 = invalid_m1;
  status->invalid_m3 = invalid_m3;
}
