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

#include <stddef.h>

/*
 * 本模块是底盘的实时执行层，数据流如下：
 *
 *  语义动作(mm、mm/s、角度、角速度)
 *      -> 距离/S形规划器生成每个20 ms周期的基础目标
 *      -> 航向角环生成目标角速度
 *      -> 角速度环生成左右轮目标差
 *      -> 四个轮速PI在逐轮前馈上追加闭环修正
 *      -> TIM PWM和方向GPIO驱动四个电机
 *
 * 所有“counts”速度均表示一个控制采样周期内的编码器计数，而不是
 * counts/s。角度统一使用mdeg（毫度），角速度使用mdps（毫度/秒）。
 * 物理参数和实车冻结参数只从chassis_calibration_65mm.h取得。
 */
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
#define CHASSIS_PIVOT_MIN_WHEEL_MM_S            800U
#define CHASSIS_PIVOT_MAX_WHEEL_MM_S            900U
#define CHASSIS_PIVOT_RAMP_MS                    500U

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
volatile uint32_t g_chassis_velocity_zero_command_count;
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
static int8_t pivot_direction;
static float pivot_target_count;
static uint32_t pivot_settle_until_ms;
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

/*
 * 所有四元素数组的下标顺序固定为：
 *   [0] M1左后，[1] M2右后，[2] M3左前，[3] M4右前。
 *
 * 由于电机镜像安装，整车向前时左侧编码器原始计数递减、右侧递增。
 * forward_sign把原始计数统一为“车轮沿当前前进方向滚动时为正”。
 */
static const int8_t forward_sign[CHASSIS_WHEEL_COUNT] = {-1, 1, -1, 1};

/*
 * M1、M3没有使用定时器编码器模式，而由A/B双边沿EXTI软件四倍频。
 * 表下标是(previous_AB << 2) | current_AB，表值为本次增量：
 * 例如00->01的下标为1、增量-1；00->11跨越两个状态，记为非法0。
 */
static const int8_t quadrature_delta[16] =
{
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

static uint8_t ReadAb(GPIO_TypeDef *port, uint16_t pin_a, uint16_t pin_b)
{
  /* 一次读取GPIOx->IDR，避免A、B分两次读取时被边沿打断而拼出假状态。 */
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
    /* 状态已经变化却没有合法相邻步进，通常表示漏边沿或信号干扰。 */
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
  /*
   * 本函数在HAL_GPIO_EXTI_Callback中运行。这里只读GPIO并累计计数，
   * 不做速度计算、PID、日志或延时，保证编码器中断尽快返回。
   */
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
  /* 最终执行器限幅：无论前馈或PI输出多大，都不能越过当前模式上限。 */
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
  /*
   * PWM硬件映射：M1=TIM5_CH1，M2=TIM2_CH1，
   * M3=TIM3_CH1，M4=TIM3_CH4。这里只写占空比较值，不改变方向GPIO。
   */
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
  /*
   * 安全停车分两层：先把四路PWM比较值清零并清空PI积分，再把八个
   * 方向脚全部拉低。这样故障、复位或模式退出后不会保留旧方向/积分。
   */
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

static void SetPivotDirections(int8_t direction)
{
  /* +1左转：左侧倒车、右侧前进；-1右转取完全镜像。 */
  if (direction > 0)
  {
    HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);
  }
  else
  {
    HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
  }
}

static MotorFeedforwardDirection WheelMotionDirection(unsigned int index)
{
  bool left_wheel;
  if (chassis_mode != CHASSIS_MODE_PIVOT)
  {
    return motion_direction;
  }
  left_wheel = (index == 0U) || (index == 2U);
  if (pivot_direction > 0)
  {
    return left_wheel ? MOTOR_FEEDFORWARD_REVERSE :
        MOTOR_FEEDFORWARD_FORWARD;
  }
  return left_wheel ? MOTOR_FEEDFORWARD_FORWARD :
      MOTOR_FEEDFORWARD_REVERSE;
}

static void SetLeftRightTargets(float left, float right)
{
  /* 同侧前后轮使用相同目标；逐轮误差仍由各自的速度PI分别修正。 */
  target_count[0] = left;
  target_count[1] = right;
  target_count[2] = left;
  target_count[3] = right;
}

static void UpdateHardwareEncoders(void)
{
  /*
   * M2使用TIM8、M4使用TIM1的16位硬件正交计数器。
   * 差值先按16位完成模2^16减法，再转int16_t恢复有符号增量，因而在
   * 单个控制周期增量不超过32767时可以自然跨越0/65535回绕点。
   */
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

  /* IMU任务会更新多个相关字段；临界区保证状态、时间戳和数值同批读取。 */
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
  ChassisMode finished_mode = chassis_mode;
  /* 所有正常完成与故障退出都汇合到这里，保证最终动作一定是停车。 */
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
  if (finished_mode == CHASSIS_MODE_PIVOT)
  {
    pivot_settle_until_ms = HAL_GetTick() + CHASSIS65_DIRECTION_SETTLE_MS;
  }
}

static void PreparePivotRun(uint32_t now)
{
  unsigned int index;
  int32_t encoder_snapshot[CHASSIS_WHEEL_COUNT];

  StopOutputs();
  SetPivotDirections(pivot_direction);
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
    PidController_Init(&speed_pid[index],
                       CHASSIS_SPEED_KP, CHASSIS_SPEED_KI,
                       CHASSIS_SPEED_KD,
                       -CHASSIS_SPEED_INTEGRAL_LIMIT,
                       CHASSIS_SPEED_INTEGRAL_LIMIT,
                       -CHASSIS65_TURN_CORRECTION_LIMIT,
                       CHASSIS65_TURN_CORRECTION_LIMIT);
    previous_count[index] = encoder_snapshot[index];
    forward_progress[index] = 0L;
    speed_x100[index] = 0L;
    HybridSpeedEstimator_Init(&speed_estimator[index],
                              &speed_estimator_config);
  }
  chassis_state = CHASSIS_STATE_RUNNING;
}

static void PrepareRun(uint32_t now)
{
  unsigned int index;
  int32_t encoder_snapshot[CHASSIS_WHEEL_COUNT];

  /* 每个新动作从确定的零PWM状态开始，再设置方向，避免带PWM换方向。 */
  StopOutputs();
  if (motion_direction == MOTOR_FEEDFORWARD_REVERSE)
  {
    SetReverseDirections();
  }
  else
  {
    SetForwardDirections();
  }
  /* 硬件编码器清零；软件编码器保持累计值并以快照作为本次动作基准。 */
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
    /* 转向允许更大的逐轮修正范围，直行则使用较保守的常规范围。 */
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
      /* 先给实测前馈，首个闭环周期再由PI补偿负载和轮间差异。 */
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
  /*
   * 直行时，航向角环把相对航向拉回0；其输出是目标角速度。
   * 随后角速度环根据陀螺仪实测值生成左右轮目标计数差。
   * 主动滚动转向使用单独实测参数，避免与小幅直行修正共用增益。
   */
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

static float Interpolate(float value,
                         float input_low,
                         float input_high,
                         float output_low,
                         float output_high)
{
  /* 在两个实车标定锚点之间做线性插值，不在这里猜测新机械参数。 */
  float fraction = (value - input_low) / (input_high - input_low);
  return output_low + fraction * (output_high - output_low);
}

static float CalculateForwardTurnRatio(float radius_cm, bool turns_left)
{
  /*
   * 理想差速关系为v_inner/v_outer=(R-B/2)/(R+B/2)。滑移转向的
   * 有效轮距B与静态几何轮距不同，因此先用左右转实测锚点校正，
   * 再让大半径时的命令比平滑趋近1.0（直行）。
   */
  float anchor_radius;
  float effective_track;
  float anchor_actual_ratio;
  float half_track;
  float required_actual_ratio;
  float command_ratio;

  if (turns_left)
  {
    anchor_radius = CHASSIS65_TURN_LEFT_ANCHOR_RADIUS_CM;
    effective_track = CHASSIS65_TURN_LEFT_EFFECTIVE_TRACK_CM;
    anchor_actual_ratio = CHASSIS65_TURN_LEFT_ACTUAL_RATIO;
  }
  else
  {
    anchor_radius = CHASSIS65_TURN_RIGHT_ANCHOR_RADIUS_CM;
    effective_track = CHASSIS65_TURN_RIGHT_EFFECTIVE_TRACK_CM;
    anchor_actual_ratio = CHASSIS65_TURN_RIGHT_ACTUAL_RATIO;
  }
  if (radius_cm <= anchor_radius)
  {
    return CHASSIS65_TURN_ANCHOR_COMMAND_RATIO;
  }

  half_track = effective_track * 0.5f;
  required_actual_ratio =
      (radius_cm - half_track) / (radius_cm + half_track);
  command_ratio = CHASSIS65_TURN_ANCHOR_COMMAND_RATIO +
      (required_actual_ratio - anchor_actual_ratio) *
      (1.0f - CHASSIS65_TURN_ANCHOR_COMMAND_RATIO) /
      (1.0f - anchor_actual_ratio);
  if (command_ratio < CHASSIS65_TURN_ANCHOR_COMMAND_RATIO)
  {
    command_ratio = CHASSIS65_TURN_ANCHOR_COMMAND_RATIO;
  }
  if (command_ratio > 1.0f) { command_ratio = 1.0f; }
  return command_ratio;
}

static float CalculateReverseTurnRatio(float radius_cm)
{
  /* 倒车非线性更明显，直接在三个实测“半径-内外轮比”锚点间插值。 */
  float command_ratio;

  if (radius_cm <= CHASSIS65_REVERSE_RADIUS_1_CM)
  {
    return CHASSIS65_REVERSE_RATIO_1;
  }
  if (radius_cm <= CHASSIS65_REVERSE_RADIUS_2_CM)
  {
    return Interpolate(radius_cm,
                       CHASSIS65_REVERSE_RADIUS_1_CM,
                       CHASSIS65_REVERSE_RADIUS_2_CM,
                       CHASSIS65_REVERSE_RATIO_1,
                       CHASSIS65_REVERSE_RATIO_2);
  }
  if (radius_cm <= CHASSIS65_REVERSE_RADIUS_3_CM)
  {
    return Interpolate(radius_cm,
                       CHASSIS65_REVERSE_RADIUS_2_CM,
                       CHASSIS65_REVERSE_RADIUS_3_CM,
                       CHASSIS65_REVERSE_RATIO_2,
                       CHASSIS65_REVERSE_RATIO_3);
  }

  /* 最后一个实测点按曲率1/R平滑连接到直行极限比1.0。 */
  command_ratio = 1.0f - (1.0f - CHASSIS65_REVERSE_RATIO_3) *
      CHASSIS65_REVERSE_RADIUS_3_CM / radius_cm;
  if (command_ratio > 1.0f) { command_ratio = 1.0f; }
  return command_ratio;
}

static float CalculateVelocityTurnRatio(void)
{
  float absolute_rate_dps =
      (float)velocity_requested_yaw_rate_mdps / 1000.0f;
  float linear_mm_s;
  float radius_cm;
  bool turns_left = velocity_requested_yaw_rate_mdps > 0L;

  if (absolute_rate_dps < 0.0f) { absolute_rate_dps = -absolute_rate_dps; }
  if (absolute_rate_dps < 0.1f)
  {
    return 1.0f;
  }
  /* 把counts/采样周期还原成mm/s，再用R=v/omega得到请求转弯半径。 */
  linear_mm_s = velocity_requested_target * 1000.0f /
      (CHASSIS65_COUNTS_PER_MM * (float)CHASSIS_SAMPLE_MS);
  /* R=v/omega；毫米换厘米，角速度由degree/s换成radian/s。 */
  radius_cm = linear_mm_s * 5.72957795f / absolute_rate_dps;

  if (motion_direction == MOTOR_FEEDFORWARD_REVERSE)
  {
    return CalculateReverseTurnRatio(radius_cm);
  }
  return CalculateForwardTurnRatio(radius_cm, turns_left);
}

static bool CommandMayStart(void)
{
  /* 新动作必须同时满足：上层安全许可、IMU新鲜、已初始化且当前空闲。 */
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
  /*
   * 有限时长直行：基础轮速固定，航向角目标固定为动作开始时的0相对角。
   * 到时按正常完成退出，主要用于有人值守的底盘验证。
   */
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
  /*
   * 相对滚动转向：四轮保持同一机械滚动方向，不做原地反转。
   * 角度环决定还需要多大角速度，角速度环再决定左右轮目标差。
   */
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
  /* distance_mm的正负只决定方向；距离规划和完成判定使用绝对路程。 */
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
      (maximum_speed_mm_s > CHASSIS65_DISTANCE_MAX_MM_S) ||
      (timeout_ms < CHASSIS_SAMPLE_MS) ||
      (timeout_ms > 90000U))
  {
    return false;
  }

  /* 使用实车冻结的9956 counts/2 m比例，并用+1000实现整数四舍五入。 */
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
  /* 距离规划器管“距终点多远应跑多快”，S形规划器管速度变化是否平滑。 */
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
  current_pwm_limit =
      (maximum_speed_mm_s > CHASSIS65_REMOTE_NORMAL_MAX_MM_S) ?
      CHASSIS65_OBSTACLE_PWM : CHASSIS65_NORMAL_PWM_LIMIT;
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
  /*
   * 连续速度接口使用车体语义单位：linear_mm_s和0.1 degree/s。
   * 正式接口禁止v=0而omega!=0，因此这里不会产生原地旋转命令。
   */
  uint32_t now = HAL_GetTick();
  MotorFeedforwardDirection requested_direction;
  float requested_counts;
  uint16_t requested_speed_mm_s;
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
      ++g_chassis_velocity_zero_command_count;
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

  if ((chassis_state == CHASSIS_STATE_RUNNING) &&
      (chassis_mode == CHASSIS_MODE_PIVOT))
  {
    /* 左右反转组合切回同向运动前，先统一零PWM并完成换向静置。 */
    Finish(CHASSIS_STATE_COMPLETE);
    return false;
  }

  requested_direction = (linear_mm_s < 0) ?
      MOTOR_FEEDFORWARD_REVERSE : MOTOR_FEEDFORWARD_FORWARD;
  requested_speed_mm_s = (uint16_t)((linear_mm_s < 0) ?
      -linear_mm_s : linear_mm_s);
  /* mm/s * counts/mm * s/周期 = counts/控制周期。 */
  requested_counts = (float)requested_speed_mm_s *
      CHASSIS65_COUNTS_PER_MM * ((float)CHASSIS_SAMPLE_MS / 1000.0f);

  if ((chassis_state == CHASSIS_STATE_RUNNING) &&
      (chassis_mode == CHASSIS_MODE_VELOCITY))
  {
    bool was_measured_turn = velocity_requested_yaw_rate_mdps != 0L;
    if (requested_direction != motion_direction)
    {
      /* 运动中禁止直接反接方向脚：先停车，等待上层在死区后重发。 */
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
        ((requested_speed_mm_s > CHASSIS65_REMOTE_NORMAL_MAX_MM_S) ?
        /* 高速直行使用已标定的越障PWM，避免1049上限让速度环大幅过冲。 */
        CHASSIS65_OBSTACLE_PWM : CHASSIS65_NORMAL_PWM_LIMIT);
    velocity_stop_requested = false;
    velocity_requested_yaw_rate_mdps = (int32_t)angular_ddeg_s * 100L;
    return true;
  }
  if (!CommandMayStart()) { return false; }
  if ((int32_t)(now - pivot_settle_until_ms) < 0) { return false; }
  if ((last_nonzero_direction != MOTOR_FEEDFORWARD_STOP) &&
      (requested_direction != last_nonzero_direction) &&
      ((uint32_t)(now - last_direction_stop_ms) <
       CHASSIS65_DIRECTION_SETTLE_MS))
  {
    /* 电机和H桥需要完整的零PWM换向静置时间。 */
    return false;
  }

  chassis_mode = CHASSIS_MODE_VELOCITY;
  motion_direction = requested_direction;
  current_pwm_limit = requested_measured_turn ?
      CHASSIS65_TURN_PWM_LIMIT :
      ((requested_speed_mm_s > CHASSIS65_REMOTE_NORMAL_MAX_MM_S) ?
      /* 高速直行使用已标定的越障PWM，避免1049上限让速度环大幅过冲。 */
      CHASSIS65_OBSTACLE_PWM : CHASSIS65_NORMAL_PWM_LIMIT);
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

bool ChassisController_SetPivotCommand(int8_t direction,
                                       uint16_t wheel_speed_mm_s)
{
  uint32_t now = HAL_GetTick();
  float requested_target;

  if (((direction != -1) && (direction != 1)) ||
      (wheel_speed_mm_s < CHASSIS_PIVOT_MIN_WHEEL_MM_S) ||
      (wheel_speed_mm_s > CHASSIS_PIVOT_MAX_WHEEL_MM_S))
  {
    return false;
  }
  requested_target = (float)wheel_speed_mm_s *
      CHASSIS65_COUNTS_PER_MM * ((float)CHASSIS_SAMPLE_MS / 1000.0f);

  if ((chassis_state == CHASSIS_STATE_RUNNING) &&
      (chassis_mode == CHASSIS_MODE_PIVOT))
  {
    if (pivot_direction != direction)
    {
      Finish(CHASSIS_STATE_COMPLETE);
      return false;
    }
    pivot_target_count = requested_target;
    return true;
  }
  if (chassis_state == CHASSIS_STATE_RUNNING)
  {
    /* 直行结束后左/右一侧需要反向，绝不带PWM直接切方向脚。 */
    Finish(CHASSIS_STATE_COMPLETE);
    pivot_settle_until_ms = now + CHASSIS65_DIRECTION_SETTLE_MS;
    return false;
  }
  if (!CommandMayStart()) { return false; }
  if ((int32_t)(now - pivot_settle_until_ms) < 0) { return false; }

  chassis_mode = CHASSIS_MODE_PIVOT;
  motion_direction = MOTOR_FEEDFORWARD_STOP;
  pivot_direction = direction;
  pivot_target_count = requested_target;
  current_pwm_limit = CHASSIS65_TURN_PWM_LIMIT;
  run_limit_ms = 0xFFFFFFFFU;
  target_yaw_mdeg = 0L;
  target_yaw_rate_mdps = 0L;
  SetLeftRightTargets(0.0f, 0.0f);
  PreparePivotRun(now);
  return true;
}

static bool UpdateTargets(uint32_t dt_ms)
{
  int32_t requested_rate_mdps;
  float feedforward;
  float difference;
  float maximum_difference;
  bool measured_rolling_turn;

  if (chassis_mode == CHASSIS_MODE_PIVOT)
  {
    uint32_t elapsed_ms = (uint32_t)(HAL_GetTick() - run_started_ms);
    float ramped_target = pivot_target_count;
    if (elapsed_ms < CHASSIS_PIVOT_RAMP_MS)
    {
      ramped_target = pivot_target_count *
          (float)elapsed_ms / (float)CHASSIS_PIVOT_RAMP_MS;
    }
    SetLeftRightTargets(ramped_target, ramped_target);
    return true;
  }

  /* 所有动作只使用相对航向，机器人上电时不要求知道绝对朝向。 */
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
  /*
   * 级联控制：角度环给requested_rate；角速度环把“目标-实测角速度”
   * 转成左右轮counts差difference。滚动转向另叠加实测角速度前馈。
   */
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
    float inner_ratio = CHASSIS65_TURN_INNER_RATIO;

    /* 转向控制器输出的绝对值作为外轮速度，内轮由实测半径映射得到。 */
    if (outer_target < 0.0f) { outer_target = -outer_target; }
    if (outer_target < CHASSIS65_TURN_OUTER_MIN_SPEED_COUNTS)
    {
      outer_target = CHASSIS65_TURN_OUTER_MIN_SPEED_COUNTS;
    }
    if (outer_target > CHASSIS65_TURN_OUTER_MAX_SPEED_COUNTS)
    {
      outer_target = CHASSIS65_TURN_OUTER_MAX_SPEED_COUNTS;
    }
    if (chassis_mode == CHASSIS_MODE_VELOCITY)
    {
      inner_ratio = CalculateVelocityTurnRatio();
    }
    inner_target = outer_target * inner_ratio;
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

  /* 直行修正也必须保留最低内轮速度，防止航向环把某侧压到堵转区。 */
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

  /*
   * 四轮原始符号先由forward_sign统一，再按倒车方向翻转，最后取平均。
   * 单轮反向打滑不允许抵消其他轮的正向路程，因此负进展钳为0。
   */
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
    /* 倒车临近终点时把经验航向偏置线性收回0，避免停车后残留偏角。 */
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

  /* 主循环可高频调用，但闭环只在达到冻结采样周期后执行一次。 */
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

  /*
   * 每轮执行链：编码器增量 -> 统一正方向 -> 混合测速 -> PI修正
   * -> 逐轮前馈 + PI -> PWM限幅。前馈承担主要输出，PI只修正误差。
   */
  for (index = 0U; index < CHASSIS_WHEEL_COUNT; ++index)
  {
    int32_t raw_delta = encoder_snapshot[index] - previous_count[index];
    int32_t forward_delta = raw_delta * forward_sign[index];
    MotorFeedforwardDirection wheel_direction =
        WheelMotionDirection(index);
    float speed;
    float correction;

    if (wheel_direction == MOTOR_FEEDFORWARD_REVERSE)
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
            wheel_direction,
            target_count[index],
            current_pwm_limit) + correction));
  }
}

static bool CheckStall(uint32_t now)
{
  /*
   * 堵转不是看瞬时速度，而是在时间窗内比较“实际正向累计计数”和
   * “目标计数×周期数×最低完成百分比”。遥控模式因频繁变速使用独立
   * 时间窗和最低计数地板；任何一个受驱动车轮不足即锁定对应故障。
   */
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

  /* 上电先撤销运动许可；初始化成功也不会自动让电机运动。 */
  safety_permit = false;
  motion_direction = MOTOR_FEEDFORWARD_STOP;
  current_pwm_limit = CHASSIS65_NORMAL_PWM_LIMIT;
  last_direction_stop_ms = 0U;
  last_nonzero_direction = MOTOR_FEEDFORWARD_STOP;
  velocity_requested_target = 0.0f;
  velocity_requested_yaw_rate_mdps = 0L;
  pivot_direction = 0;
  pivot_target_count = 0.0f;
  pivot_settle_until_ms = 0U;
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
  g_chassis_velocity_zero_command_count = 0U;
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

  /* 防止Keil工程或CubeMX映射错误：句柄与预期定时器不符就拒绝启动。 */
  if ((htim5.Instance != TIM5) || (htim2.Instance != TIM2) ||
      (htim3.Instance != TIM3) || (htim8.Instance != TIM8) ||
      (htim1.Instance != TIM1))
  {
    chassis_state = CHASSIS_STATE_INIT_FAULT;
    return HAL_ERROR;
  }
  /* PWM和硬件编码器任一启动失败都保持四轮停车并返回初始化故障。 */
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
  /* 清掉上电残留EXTI标志，并先读取AB初态，再开放软件编码器计数。 */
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
  /* 许可只能由整车安全层授予；运行中一旦撤销必须当周期停车。 */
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

  /*
   * 安全检查顺序有意早于闭环输出：运行状态 -> 本地许可 -> IMU新鲜度
   * -> 控制更新 -> 堵转 -> 动作完成/超时。任一失败都经Finish停车。
   */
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
  /* 急停不等待下一个20 ms控制周期，立即撤销许可并直接清硬件输出。 */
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
  /* 遥测也使用一致快照，避免同一帧中四轮数据来自不同中断时刻。 */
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
  status->pivot_direction = pivot_direction;
  status->invalid_m1 = invalid_m1;
  status->invalid_m3 = invalid_m3;
}
