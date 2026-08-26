#include "chassis_controller.h"

#include "app_config.h"
#include "chassis_calibration_65mm.h"
#include "distance_profile_controller.h"
#include "hybrid_speed_estimator.h"
#include "motor_feedforward.h"
#include "onboard_imu_test.h"
#include "pid_controller.h"
#include "s_curve_velocity_profile.h"
#include "tim.h"
#include "yaw_angle_controller.h"
#include "yaw_rate_controller.h"

#define CHASSIS_SAMPLE_MS                    CHASSIS65_CONTROL_PERIOD_MS
#define CHASSIS_STALL_WINDOW_MS             CHASSIS65_STALL_WINDOW_MS
#define CHASSIS_MIN_PROGRESS_PERCENT        CHASSIS65_STALL_MIN_PROGRESS_PERCENT
#define CHASSIS_SPEED_KP                    CHASSIS65_SPEED_KP
#define CHASSIS_SPEED_KI                    CHASSIS65_SPEED_KI
#define CHASSIS_SPEED_KD                    CHASSIS65_SPEED_KD
#define CHASSIS_SPEED_INTEGRAL_LIMIT        CHASSIS65_SPEED_INTEGRAL_LIMIT
#define CHASSIS_SPEED_CORRECTION_LIMIT      CHASSIS65_SPEED_CORRECTION_LIMIT
#define CHASSIS_MAX_PWM                     CHASSIS65_NORMAL_PWM_LIMIT
#define CHASSIS_MAX_TIMED_TARGET              40.0f
#define CHASSIS_MIN_ARC_BASE_TARGET           20.0f
#define CHASSIS_MAX_ARC_BASE_TARGET           40.0f
#define CHASSIS_MAX_TIMED_MS               10000U
#define CHASSIS_MAX_TURN_TIMEOUT_MS         90000U
#define CHASSIS_MAX_ARC_ANGLE_MDEG          180000L

static PidController speed_pid[CHASSIS_WHEEL_COUNT];
static HybridSpeedEstimator speed_estimator[CHASSIS_WHEEL_COUNT];
static const HybridSpeedEstimatorConfig speed_estimator_config =
{
  CHASSIS65_SPEED_EST_NOMINAL_SAMPLE_MS,
  CHASSIS65_SPEED_EST_MAXIMUM_WINDOW_MS,
  CHASSIS65_SPEED_EST_ZERO_TIMEOUT_MS,
  CHASSIS65_SPEED_EST_LOW_COUNT_THRESHOLD,
  CHASSIS65_SPEED_EST_FILTER_ALPHA
};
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
static uint32_t last_direction_stop_ms;
static MotorFeedforwardDirection last_nonzero_direction;
static int32_t yaw_started_mdeg;
static int32_t relative_yaw_mdeg;
static int32_t target_yaw_mdeg;
static int32_t target_yaw_rate_mdps;
static int32_t filtered_yaw_rate_mdps;
static uint32_t imu_sample_tick_ms;
static int32_t control_yaw_mdeg;
static int32_t control_yaw_rate_mdps;
static float arc_base_target;
static float velocity_requested_target;
static int32_t velocity_requested_yaw_rate_mdps;
static bool velocity_stop_requested;
static MotorFeedforwardDirection motion_direction;
static uint16_t current_pwm_limit;
static int32_t distance_start[CHASSIS_WHEEL_COUNT];
static int32_t distance_target_counts;
static int32_t distance_progress_counts;
static int32_t distance_remaining_counts;
static DistanceProfileController distance_profile;
static SCurveVelocityProfile velocity_profile;
static const SCurveVelocityProfileConfig velocity_profile_config =
{
  CHASSIS65_SCURVE_MAX_ACCELERATION,
  CHASSIS65_SCURVE_MAX_JERK
};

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
  if (value >= (float)current_pwm_limit)
  {
    return current_pwm_limit;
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

static void SetReverseDirections(void)
{
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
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

static void SnapshotEncoderCounts(int32_t snapshot[CHASSIS_WHEEL_COUNT])
{
  unsigned int index;
  uint32_t interrupt_state = __get_PRIMASK();

  /* M1/M3由EXTI中断更新。一次临界区快照保证四轮属于同一控制时刻。 */
  __disable_irq();
  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    snapshot[index] = encoder_count[index];
  }
  __set_PRIMASK(interrupt_state);
}

static bool SnapshotFreshImu(uint32_t now,
                             int32_t *yaw_mdeg,
                             int32_t *yaw_rate_mdps)
{
  uint32_t interrupt_state = __get_PRIMASK();
  OnboardImuTestState state;
  bool sample_valid;

  __disable_irq();
  state = g_onboard_imu_test_state;
  sample_valid = g_onboard_imu_test_sample.valid;
  imu_sample_tick_ms = g_onboard_imu_test_sample.sample_tick_ms;
  *yaw_mdeg = g_onboard_imu_test_yaw_mdeg;
  *yaw_rate_mdps = g_onboard_imu_test_yaw_rate_mdps;
  __set_PRIMASK(interrupt_state);

  return (state == ONBOARD_IMU_TEST_READY) && sample_valid &&
      ((uint32_t)(now - imu_sample_tick_ms) <=
       CHASSIS65_IMU_MAX_SAMPLE_AGE_MS);
}

static void Finish(ChassisState state)
{
  if (motion_direction != MOTOR_FEEDFORWARD_STOP)
  {
    last_nonzero_direction = motion_direction;
    last_direction_stop_ms = HAL_GetTick();
  }
  StopOutputs();
  SCurveVelocityProfile_Stop(&velocity_profile);
  chassis_state = state;
  chassis_mode = CHASSIS_MODE_STOPPED;
  motion_direction = MOTOR_FEEDFORWARD_STOP;
  target_yaw_rate_mdps = 0L;
  SetLeftRightTargets(0.0f, 0.0f);
}

static void PrepareRun(uint32_t now)
{
  unsigned int index;
  int32_t encoder_snapshot[CHASSIS_WHEEL_COUNT];

  StopOutputs();
  if (motion_direction == MOTOR_FEEDFORWARD_REVERSE)
  {
    SetReverseDirections();
  }
  else
  {
    SetForwardDirections();
  }
  __HAL_TIM_SET_COUNTER(&htim8, 0U);
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  m2_counter = 0U;
  m4_counter = 0U;
  encoder_count[1] = 0L;
  encoder_count[3] = 0L;
  SnapshotEncoderCounts(encoder_snapshot);
  yaw_started_mdeg = control_yaw_mdeg;
  relative_yaw_mdeg = 0L;
  run_started_ms = now;
  last_control_ms = now;
  stall_window_started_ms = now;

  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    bool measured_velocity_turn =
        (chassis_mode == CHASSIS_MODE_VELOCITY) &&
        (velocity_requested_yaw_rate_mdps != 0L);
    float correction_limit = ((chassis_mode ==
        CHASSIS_MODE_RELATIVE_ROLLING_TURN) || measured_velocity_turn) ?
        CHASSIS65_TURN_CORRECTION_LIMIT : CHASSIS_SPEED_CORRECTION_LIMIT;
    PidController_Init(&speed_pid[index],
                       CHASSIS_SPEED_KP,
                       CHASSIS_SPEED_KI,
                       CHASSIS_SPEED_KD,
                       -CHASSIS_SPEED_INTEGRAL_LIMIT,
                       CHASSIS_SPEED_INTEGRAL_LIMIT,
                       -correction_limit,
                       correction_limit);
    previous_count[index] = encoder_snapshot[index];
    forward_progress[index] = 0L;
    speed_x100[index] = 0L;
    HybridSpeedEstimator_Init(&speed_estimator[index],
                              &speed_estimator_config);
    if (target_count[index] > 0.1f)
    {
      WritePwm(index, MotorFeedforward_Calculate(
          (uint8_t)index,
          motion_direction,
          target_count[index],
          current_pwm_limit));
    }
  }
  chassis_state = CHASSIS_STATE_RUNNING;
}

static void ConfigureVelocityYawControllers(bool measured_turn)
{
  yaw_started_mdeg = control_yaw_mdeg;
  relative_yaw_mdeg = 0L;
  target_yaw_mdeg = 0L;
  YawAngleController_Init(&yaw_angle_controller,
                          0L,
                          CHASSIS65_HEADING_TOLERANCE_MDEG,
                          CHASSIS65_HEADING_KP,
                          CHASSIS65_HEADING_MAX_RATE_MDPS);
  if (measured_turn)
  {
    YawRateController_Init(&yaw_rate_controller,
                           0.0f, 0.0f,
                           CHASSIS65_TURN_YAW_RATE_KP,
                           CHASSIS65_TURN_YAW_RATE_KI,
                           CHASSIS65_TURN_YAW_INTEGRAL_LIMIT,
                           CHASSIS65_TURN_YAW_INTEGRAL_ZONE_DPS,
                           CHASSIS65_TURN_YAW_MAX_DIFF_COUNTS,
                           CHASSIS65_YAW_FILTER_ALPHA);
  }
  else
  {
    YawRateController_Init(&yaw_rate_controller,
                           0.0f, 0.0f,
                           CHASSIS65_YAW_RATE_KP,
                           CHASSIS65_YAW_RATE_KI,
                           CHASSIS65_YAW_RATE_INTEGRAL_LIMIT,
                           CHASSIS65_YAW_RATE_INTEGRAL_ZONE_DPS,
                           CHASSIS65_YAW_RATE_MAX_DIFF_COUNTS,
                           CHASSIS65_YAW_FILTER_ALPHA);
  }
}

static bool CommandMayStart(void)
{
  uint32_t now = HAL_GetTick();

  if (!safety_permit)
  {
    return false;
  }
  if (!SnapshotFreshImu(now, &control_yaw_mdeg, &control_yaw_rate_mdps))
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
  motion_direction = MOTOR_FEEDFORWARD_FORWARD;
  current_pwm_limit = CHASSIS65_NORMAL_PWM_LIMIT;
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
      (base_counts_per_sample <= CHASSIS65_TURN_INNER_SPEED_COUNTS) ||
      (absolute_yaw < 1000L) ||
      (absolute_yaw > CHASSIS_MAX_ARC_ANGLE_MDEG) ||
      (timeout_ms < CHASSIS_SAMPLE_MS) ||
      (timeout_ms > CHASSIS_MAX_TURN_TIMEOUT_MS))
  {
    return false;
  }

  chassis_mode = CHASSIS_MODE_RELATIVE_ROLLING_TURN;
  motion_direction = MOTOR_FEEDFORWARD_FORWARD;
  current_pwm_limit = CHASSIS65_TURN_PWM_LIMIT;
  run_limit_ms = timeout_ms;
  arc_base_target = base_counts_per_sample;
  target_yaw_mdeg = requested_yaw_mdeg;
  SetLeftRightTargets(base_counts_per_sample, base_counts_per_sample);
  YawAngleController_Init(&yaw_angle_controller,
                          requested_yaw_mdeg,
                          CHASSIS65_TURN_TOLERANCE_MDEG,
                          120.0f,
                          CHASSIS65_TURN_MAX_RATE_MDPS);
  YawRateController_Init(&yaw_rate_controller,
                         0.0f, 0.0f,
                         CHASSIS65_TURN_YAW_RATE_KP,
                         CHASSIS65_TURN_YAW_RATE_KI,
                         CHASSIS65_TURN_YAW_INTEGRAL_LIMIT,
                         CHASSIS65_TURN_YAW_INTEGRAL_ZONE_DPS,
                         CHASSIS65_TURN_YAW_MAX_DIFF_COUNTS,
                         CHASSIS65_YAW_FILTER_ALPHA);
  PrepareRun(now);
  return true;
}

bool ChassisController_StartDistance(int32_t distance_mm,
                                     uint16_t maximum_speed_mm_s,
                                     uint32_t timeout_ms)
{
  uint32_t now = HAL_GetTick();
  uint32_t absolute_distance_mm;
  float cruise_counts;
  int32_t slowdown_counts;
  unsigned int index;
  int32_t encoder_snapshot[CHASSIS_WHEEL_COUNT];

  if (distance_mm < 0L)
  {
    absolute_distance_mm = (uint32_t)(-distance_mm);
    motion_direction = MOTOR_FEEDFORWARD_REVERSE;
  }
  else
  {
    absolute_distance_mm = (uint32_t)distance_mm;
    motion_direction = MOTOR_FEEDFORWARD_FORWARD;
  }
  if (!CommandMayStart() || (absolute_distance_mm < 1U) ||
      (absolute_distance_mm > 4000U) || (maximum_speed_mm_s < 80U) ||
      (maximum_speed_mm_s > 300U) || (timeout_ms < CHASSIS_SAMPLE_MS) ||
      (timeout_ms > 90000U))
  {
    return false;
  }

  distance_target_counts = (int32_t)(
      ((uint64_t)absolute_distance_mm *
       (uint64_t)CHASSIS65_COUNTS_PER_2000MM + 1000ULL) / 2000ULL);
  cruise_counts = (float)maximum_speed_mm_s * CHASSIS65_COUNTS_PER_MM *
      ((float)CHASSIS_SAMPLE_MS / 1000.0f);
  slowdown_counts = CHASSIS65_DISTANCE_SLOWDOWN_COUNTS;
  if (slowdown_counts > distance_target_counts)
  {
    slowdown_counts = distance_target_counts;
  }
  DistanceProfileController_Init(&distance_profile,
      distance_target_counts,
      slowdown_counts,
      CHASSIS65_DISTANCE_ACCELERATION_MS,
      CHASSIS65_MIN_RELIABLE_SPEED_COUNTS,
      cruise_counts);
  SCurveVelocityProfile_Init(&velocity_profile,
                             &velocity_profile_config,
                             0.0f);
  chassis_mode = CHASSIS_MODE_DISTANCE;
  current_pwm_limit = CHASSIS65_NORMAL_PWM_LIMIT;
  run_limit_ms = timeout_ms;
  arc_base_target = 0.0f;
  distance_progress_counts = 0L;
  distance_remaining_counts = distance_target_counts;
  target_yaw_mdeg = (motion_direction == MOTOR_FEEDFORWARD_REVERSE) ?
      CHASSIS65_REVERSE_HEADING_MDEG : CHASSIS65_FORWARD_HEADING_MDEG;
  SetLeftRightTargets(0.0f, 0.0f);
  YawAngleController_Init(&yaw_angle_controller,
                          target_yaw_mdeg,
                          CHASSIS65_HEADING_TOLERANCE_MDEG,
                          CHASSIS65_HEADING_KP,
                          CHASSIS65_HEADING_MAX_RATE_MDPS);
  YawRateController_Init(&yaw_rate_controller,
                         0.0f, 0.0f,
                         CHASSIS65_YAW_RATE_KP,
                         CHASSIS65_YAW_RATE_KI,
                         CHASSIS65_YAW_RATE_INTEGRAL_LIMIT,
                         CHASSIS65_YAW_RATE_INTEGRAL_ZONE_DPS,
                         CHASSIS65_YAW_RATE_MAX_DIFF_COUNTS,
                         CHASSIS65_YAW_FILTER_ALPHA);
  PrepareRun(now);
  SnapshotEncoderCounts(encoder_snapshot);
  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    distance_start[index] = encoder_snapshot[index];
  }
  return true;
}

bool ChassisController_SetVelocityCommand(int16_t linear_mm_s,
                                          int16_t angular_ddeg_s)
{
  uint32_t now = HAL_GetTick();
  MotorFeedforwardDirection requested_direction;
  float requested_counts;
  bool requested_measured_turn = angular_ddeg_s != 0;

  if ((linear_mm_s < -(int16_t)CHASSIS65_REMOTE_REVERSE_MAX_MM_S) ||
      (linear_mm_s > (int16_t)CHASSIS65_REMOTE_FORWARD_MAX_MM_S) ||
      (angular_ddeg_s < -600) || (angular_ddeg_s > 600) ||
      ((linear_mm_s == 0) && (angular_ddeg_s != 0)))
  {
    return false;
  }
  if ((linear_mm_s == 0) && (angular_ddeg_s == 0))
  {
    if ((chassis_state == CHASSIS_STATE_RUNNING) &&
        (chassis_mode == CHASSIS_MODE_VELOCITY))
    {
      /* 有人遥控采用死手停车：零速帧到达后当周期四PWM清零。 */
      Finish(CHASSIS_STATE_COMPLETE);
      return true;
    }
    if (chassis_state == CHASSIS_STATE_RUNNING)
    {
      Finish(CHASSIS_STATE_COMPLETE);
    }
    return true;
  }

  requested_direction = (linear_mm_s < 0) ?
      MOTOR_FEEDFORWARD_REVERSE : MOTOR_FEEDFORWARD_FORWARD;
  requested_counts = (float)((linear_mm_s < 0) ? -linear_mm_s : linear_mm_s) *
      CHASSIS65_COUNTS_PER_MM * ((float)CHASSIS_SAMPLE_MS / 1000.0f);

  if ((chassis_state == CHASSIS_STATE_RUNNING) &&
      (chassis_mode == CHASSIS_MODE_VELOCITY))
  {
    bool was_measured_turn = velocity_requested_yaw_rate_mdps != 0L;
    if (requested_direction != motion_direction)
    {
      Finish(CHASSIS_STATE_COMPLETE);
      return false;
    }
    if (was_measured_turn != requested_measured_turn)
    {
      ConfigureVelocityYawControllers(requested_measured_turn);
    }
    velocity_requested_target = requested_counts;
    current_pwm_limit = requested_measured_turn ?
        CHASSIS65_TURN_PWM_LIMIT :
        ((linear_mm_s > (int16_t)CHASSIS65_REMOTE_NORMAL_MAX_MM_S) ?
        CHASSIS65_IMPACT_PWM_LIMIT : CHASSIS65_NORMAL_PWM_LIMIT);
    velocity_stop_requested = false;
    velocity_requested_yaw_rate_mdps = (int32_t)angular_ddeg_s * 100L;
    return true;
  }
  if (!CommandMayStart()) { return false; }
  if ((last_nonzero_direction != MOTOR_FEEDFORWARD_STOP) &&
      (requested_direction != last_nonzero_direction) &&
      ((uint32_t)(now - last_direction_stop_ms) <
       CHASSIS65_DIRECTION_SETTLE_MS))
  {
    return false;
  }

  chassis_mode = CHASSIS_MODE_VELOCITY;
  motion_direction = requested_direction;
  current_pwm_limit = requested_measured_turn ?
      CHASSIS65_TURN_PWM_LIMIT :
      ((linear_mm_s > (int16_t)CHASSIS65_REMOTE_NORMAL_MAX_MM_S) ?
      CHASSIS65_IMPACT_PWM_LIMIT : CHASSIS65_NORMAL_PWM_LIMIT);
  run_limit_ms = 0xFFFFFFFFU;
  velocity_requested_target = requested_counts;
  velocity_stop_requested = false;
  velocity_requested_yaw_rate_mdps = (int32_t)angular_ddeg_s * 100L;
  arc_base_target = 0.0f;
  SetLeftRightTargets(0.0f, 0.0f);
  SCurveVelocityProfile_Init(&velocity_profile,
                             &velocity_profile_config,
                             0.0f);
  ConfigureVelocityYawControllers(requested_measured_turn);
  PrepareRun(now);
  return true;
}

static bool UpdateTargets(uint32_t dt_ms)
{
  int32_t requested_rate_mdps;
  float feedforward;
  float difference;
  float maximum_difference;
  bool measured_rolling_turn;

  relative_yaw_mdeg = control_yaw_mdeg - yaw_started_mdeg;
  if (chassis_mode == CHASSIS_MODE_VELOCITY)
  {
    if (velocity_requested_yaw_rate_mdps != 0L)
    {
      requested_rate_mdps = velocity_requested_yaw_rate_mdps;
    }
    else
    {
      requested_rate_mdps = YawAngleController_Update(&yaw_angle_controller,
                                                       relative_yaw_mdeg);
    }
    /*
     * 倒车时同一左右轮速差产生的车体偏航方向与前进相反。
     * 显式A/D转向和S直行的IMU航向保持都必须反号；旧代码只反转
     * 显式转向，导致倒车直行的微小航向误差被正反馈放大。
     */
    if (motion_direction == MOTOR_FEEDFORWARD_REVERSE)
    {
      requested_rate_mdps = -requested_rate_mdps;
    }
  }
  else
  {
    requested_rate_mdps = YawAngleController_Update(&yaw_angle_controller,
                                                     relative_yaw_mdeg);
  }
  measured_rolling_turn =
      (chassis_mode == CHASSIS_MODE_RELATIVE_ROLLING_TURN) ||
      ((chassis_mode == CHASSIS_MODE_VELOCITY) &&
       (velocity_requested_yaw_rate_mdps != 0L));
  if (measured_rolling_turn)
  {
    feedforward = ((float)requested_rate_mdps / 1000.0f) *
        CHASSIS65_TURN_YAW_FF_PER_DPS;
  }
  else
  {
    feedforward = 0.0f;
  }
  YawRateController_SetTarget(&yaw_rate_controller,
                              (float)requested_rate_mdps / 1000.0f,
                              feedforward);
  difference = YawRateController_Update(&yaw_rate_controller,
                                        control_yaw_rate_mdps,
                                        (float)dt_ms / 1000.0f);
  target_yaw_rate_mdps = requested_rate_mdps;
  filtered_yaw_rate_mdps =
      (int32_t)(yaw_rate_controller.filtered_rate_dps * 1000.0f);

  if (measured_rolling_turn)
  {
    float outer_target = difference;
    float inner_target;

    if (outer_target < 0.0f) { outer_target = -outer_target; }
    if (outer_target < CHASSIS65_TURN_OUTER_MIN_SPEED_COUNTS)
    {
      outer_target = CHASSIS65_TURN_OUTER_MIN_SPEED_COUNTS;
    }
    if (outer_target > CHASSIS65_TURN_OUTER_MAX_SPEED_COUNTS)
    {
      outer_target = CHASSIS65_TURN_OUTER_MAX_SPEED_COUNTS;
    }
    inner_target = outer_target * CHASSIS65_TURN_INNER_RATIO;
    if (inner_target < CHASSIS65_TURN_INNER_SPEED_COUNTS)
    {
      inner_target = CHASSIS65_TURN_INNER_SPEED_COUNTS;
    }

    /*
     * 精确复用Mode116/117/120的实测滚动转向映射：
     * 正角速度时左内右外，负角速度时左外右内。
     * 倒车请求已在上方反号，因此自然得到Mode120的镜像关系。
     */
    if (requested_rate_mdps > 0L)
    {
      SetLeftRightTargets(inner_target, outer_target);
    }
    else
    {
      SetLeftRightTargets(outer_target, inner_target);
    }
    return true;
  }

  maximum_difference = arc_base_target - CHASSIS65_TURN_INNER_SPEED_COUNTS;
  if ((chassis_mode == CHASSIS_MODE_RELATIVE_ROLLING_TURN) &&
      (maximum_difference <= 0.0f))
  {
    Finish(CHASSIS_STATE_TURN_AUTHORITY_FAULT);
    return false;
  }
  if (maximum_difference < 0.0f) { maximum_difference = 0.0f; }
  if (difference > maximum_difference)
  {
    difference = maximum_difference;
  }
  if (difference < -maximum_difference)
  {
    difference = -maximum_difference;
  }
  SetLeftRightTargets(arc_base_target - difference,
                      arc_base_target + difference);
  return true;
}

static void UpdateDistanceTarget(uint32_t now,
                                 uint32_t dt_ms,
                                 const int32_t encoder_snapshot[])
{
  int64_t progress_sum = 0;
  unsigned int index;
  float requested_speed;

  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    int32_t delta = encoder_snapshot[index] - distance_start[index];
    int32_t progress = delta * (int32_t)forward_sign[index];
    if (motion_direction == MOTOR_FEEDFORWARD_REVERSE)
    {
      progress = -progress;
    }
    if (progress < 0L) { progress = 0L; }
    progress_sum += progress;
  }
  distance_progress_counts = (int32_t)(progress_sum / 4LL);
  distance_remaining_counts = distance_target_counts - distance_progress_counts;
  if (distance_remaining_counts < 0L) { distance_remaining_counts = 0L; }

  if ((motion_direction == MOTOR_FEEDFORWARD_REVERSE) &&
      (distance_remaining_counts < CHASSIS65_REVERSE_HEADING_RETURN_COUNTS))
  {
    target_yaw_mdeg = (int32_t)(
        ((int64_t)CHASSIS65_REVERSE_HEADING_MDEG *
         (int64_t)distance_remaining_counts) /
        (int64_t)CHASSIS65_REVERSE_HEADING_RETURN_COUNTS);
    YawAngleController_SetTarget(&yaw_angle_controller, target_yaw_mdeg);
  }
  requested_speed = DistanceProfileController_Update(
      &distance_profile,
      distance_progress_counts,
      (uint32_t)(now - run_started_ms));
  arc_base_target = SCurveVelocityProfile_Update(
      &velocity_profile, requested_speed, dt_ms);
}

static void UpdateControl(uint32_t now)
{
  uint32_t dt_ms = (uint32_t)(now - last_control_ms);
  unsigned int index;
  int32_t encoder_snapshot[CHASSIS_WHEEL_COUNT];

  if (dt_ms < CHASSIS_SAMPLE_MS)
  {
    return;
  }
  last_control_ms = now;
  UpdateHardwareEncoders();
  SnapshotEncoderCounts(encoder_snapshot);
  if (chassis_mode == CHASSIS_MODE_VELOCITY)
  {
    arc_base_target = SCurveVelocityProfile_Update(
        &velocity_profile, velocity_requested_target, dt_ms);
  }
  if (chassis_mode == CHASSIS_MODE_DISTANCE)
  {
    UpdateDistanceTarget(now, dt_ms, encoder_snapshot);
  }
  if (!UpdateTargets(dt_ms))
  {
    return;
  }

  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    int32_t raw_delta = encoder_snapshot[index] - previous_count[index];
    int32_t forward_delta = raw_delta * forward_sign[index];
    float speed;
    float correction;

    if (motion_direction == MOTOR_FEEDFORWARD_REVERSE)
    {
      forward_delta = -forward_delta;
    }
    speed = HybridSpeedEstimator_Update(&speed_estimator[index],
                                        forward_delta,
                                        dt_ms);
    previous_count[index] = encoder_snapshot[index];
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
    WritePwm(index, LimitPwm(
        (float)MotorFeedforward_Calculate(
            (uint8_t)index,
            motion_direction,
            target_count[index],
            current_pwm_limit) + correction));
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
  uint32_t window_ms = CHASSIS_STALL_WINDOW_MS;
  uint32_t minimum_progress_percent = CHASSIS_MIN_PROGRESS_PERCENT;
  int32_t minimum_progress_floor = CHASSIS65_STALL_MIN_PROGRESS_COUNTS;

  if (chassis_mode == CHASSIS_MODE_VELOCITY)
  {
    window_ms = CHASSIS65_REMOTE_STALL_WINDOW_MS;
    minimum_progress_percent =
        CHASSIS65_REMOTE_STALL_MIN_PROGRESS_PERCENT;
    minimum_progress_floor = CHASSIS65_REMOTE_STALL_MIN_PROGRESS_COUNTS;
  }

  if ((uint32_t)(now - stall_window_started_ms) < window_ms)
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
        ((float)window_ms / (float)CHASSIS_SAMPLE_MS) *
        (float)minimum_progress_percent / 100.0f);
    if (minimum_progress < minimum_progress_floor)
    {
      minimum_progress = minimum_progress_floor;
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
  motion_direction = MOTOR_FEEDFORWARD_STOP;
  current_pwm_limit = CHASSIS65_NORMAL_PWM_LIMIT;
  last_direction_stop_ms = 0U;
  last_nonzero_direction = MOTOR_FEEDFORWARD_STOP;
  velocity_requested_target = 0.0f;
  velocity_requested_yaw_rate_mdps = 0L;
  velocity_stop_requested = false;
  distance_target_counts = 0L;
  distance_progress_counts = 0L;
  distance_remaining_counts = 0L;
  SCurveVelocityProfile_Init(&velocity_profile,
                             &velocity_profile_config,
                             0.0f);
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
    HybridSpeedEstimator_Init(&speed_estimator[index],
                              &speed_estimator_config);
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
  now = HAL_GetTick();
  if (!SnapshotFreshImu(now, &control_yaw_mdeg, &control_yaw_rate_mdps))
  {
    Finish(CHASSIS_STATE_IMU_FAULT);
    return;
  }

  elapsed = (uint32_t)(now - run_started_ms);
  UpdateControl(now);
  if (CheckStall(now))
  {
    return;
  }

  if ((chassis_mode == CHASSIS_MODE_RELATIVE_ROLLING_TURN) &&
      YawAngleController_IsComplete(&yaw_angle_controller,
                                    relative_yaw_mdeg))
  {
    Finish(CHASSIS_STATE_COMPLETE);
    return;
  }
  if ((chassis_mode == CHASSIS_MODE_DISTANCE) &&
      DistanceProfileController_IsComplete(&distance_profile,
                                           distance_progress_counts))
  {
    Finish(CHASSIS_STATE_COMPLETE);
    return;
  }
  if ((chassis_mode == CHASSIS_MODE_VELOCITY) &&
      velocity_stop_requested && (arc_base_target <= 0.1f))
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
  int32_t encoder_snapshot[CHASSIS_WHEEL_COUNT];
  if (status == NULL)
  {
    return;
  }
  status->state = chassis_state;
  status->mode = chassis_mode;
  status->elapsed_ms = (chassis_state == CHASSIS_STATE_RUNNING) ?
      (uint32_t)(HAL_GetTick() - run_started_ms) : 0U;
  SnapshotEncoderCounts(encoder_snapshot);
  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    status->encoder_count[index] = encoder_snapshot[index];
    status->speed_x100[index] = speed_x100[index];
    status->pwm[index] = wheel_pwm[index];
  }
  status->left_target_x100 = (int32_t)(target_count[0] * 100.0f);
  status->right_target_x100 = (int32_t)(target_count[1] * 100.0f);
  status->relative_yaw_mdeg = relative_yaw_mdeg;
  status->target_yaw_mdeg = target_yaw_mdeg;
  status->target_yaw_rate_mdps = target_yaw_rate_mdps;
  status->filtered_yaw_rate_mdps = filtered_yaw_rate_mdps;
  status->distance_target_counts = distance_target_counts;
  status->distance_progress_counts = distance_progress_counts;
  status->distance_remaining_counts = distance_remaining_counts;
  status->motion_direction = (int8_t)motion_direction;
  status->invalid_m1 = invalid_m1;
  status->invalid_m3 = invalid_m3;
}
