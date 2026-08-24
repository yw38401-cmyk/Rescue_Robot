#include "motor_four_speed_pid.h"

#include "onboard_imu_test.h"
#include "pid_controller.h"
#if defined(SPEED_PID_RDK_ACTIVE_VARIANT) || \
    defined(SPEED_PID_ENCODER_HEADING_HOLD_VARIANT)
#include "processed_imu_yaw.h"
#endif
#ifdef SPEED_PID_IMU_SIDESLIP_VARIANT
#include "imu_sideslip_observer.h"
#endif
#ifdef SPEED_PID_HYBRID_SPEED_VARIANT
#include "hybrid_speed_estimator.h"
#endif
#if defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT) || \
    defined(SPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT)
#include "pwm_feedforward_model.h"
#endif
#if defined(SPEED_PID_DISTANCE_VARIANT) || \
    defined(SPEED_PID_RDK_ACTIVE_VARIANT)
#include "distance_profile_controller.h"
#endif
#if defined(SPEED_PID_S_CURVE_DISTANCE_VARIANT) || \
    defined(SPEED_PID_RDK_ACTIVE_VARIANT)
#include "s_curve_velocity_profile.h"
#endif
#include "tim.h"
#include "yaw_angle_controller.h"
#include "yaw_rate_controller.h"

#define SPEED_PID_MIN_PROGRESS_PERCENT 10U
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
/* 电脑遥控会频繁松键、换向和小半径转弯。遥控版按每个控制周期的
 * 实际轮速目标累计期望脉冲，并给机械换向留出更长确认时间；真正持续
 * 无脉冲仍会在800 ms内锁止，通信、IMU和急停保护不受影响。 */
#define SPEED_PID_REMOTE_STALL_MS 800U
#define SPEED_PID_REMOTE_MIN_PROGRESS_PERCENT 5U
#define SPEED_PID_REMOTE_MIN_PROGRESS_COUNTS 15
#endif
#define SPEED_PID_PIVOT_REVERSAL_PAUSE_MS 800U
#define SPEED_PID_DIRECTION_CHANGE_PAUSE_MS 800U
#define SPEED_PID_L_PATH_PAUSE_MS 800U
#define SPEED_PID_ARC_RETURN_PAUSE_MS 800U
#define SPEED_PID_L_TURN_TARGET_MDEG 90000L
#define SPEED_PID_L_TURN_TOLERANCE_MDEG 3000L
#define SPEED_PID_L_TURN_ANGLE_KP 1.5f
#define SPEED_PID_L_TURN_MAX_RATE_MDPS 45000L
#define SPEED_PID_L_TURN_YAW_KP 0.4f
#define SPEED_PID_L_TURN_YAW_KI 0.2f
#define SPEED_PID_L_TURN_YAW_INTEGRAL_LIMIT 5.0f
#define SPEED_PID_L_TURN_YAW_INTEGRAL_ZONE_DPS 5.0f
#define SPEED_PID_L_TURN_MAX_SPEED_COUNTS 50.0f
#define SPEED_PID_L_TURN_FEEDFORWARD_PER_DPS 1.11f
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
/* 实测约7067编码计数/m，控制周期20 ms。 */
#define SPEED_PID_RDK_COUNTS_PER_MM 7.067f
#define SPEED_PID_RDK_ACTIVE_PHASE 340U
#define SPEED_PID_RDK_DISTANCE_PHASE 341U
#define SPEED_PID_RDK_YAW_SLEW_MDPS_PER_SAMPLE 1000L
#define SPEED_PID_RDK_DIRECTION_PAUSE_MS 200U
#define SPEED_PID_RDK_DISTANCE_MIN_SPEED_COUNTS 6.0f
#define SPEED_PID_RDK_DISTANCE_ACCELERATION_MS 400U
#define SPEED_PID_RDK_DISTANCE_SLOWDOWN_FACTOR 1.2f
#define SPEED_PID_RDK_HEADING_TOLERANCE_MDEG 150L
#define SPEED_PID_RDK_HEADING_KP_MDPS_PER_MDEG 2L
#define SPEED_PID_RDK_HEADING_MAX_RATE_MDPS 2000L
/* 中速左右弧B_eff约281～317 mm，本轮取300 mm中心值。
 * 7.067 counts/mm下，左右累计差1 count约等于0.027°航向。 */
#define SPEED_PID_RDK_ENCODER_YAW_MDEG_PER_COUNT 27L
#endif
#ifdef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
#define SPEED_PID_OFFLINE_ENCODER_YAW_MDEG_PER_COUNT 27L
#endif
#ifdef SPEED_PID_IDENTIFICATION_VARIANT
#define SPEED_PID_IDENT_FORWARD_PHASE 40U
#define SPEED_PID_IDENT_PAUSE_PHASE 41U
#define SPEED_PID_IDENT_REVERSE_PHASE 42U
#define SPEED_PID_IDENT_FIRST_PWM 80U
#define SPEED_PID_IDENT_PWM_STEP 20U
#define SPEED_PID_IDENT_LAST_PWM 240U
#define SPEED_PID_IDENT_STEP_MS 1000U
#define SPEED_PID_IDENT_PAUSE_MS 800U
#define SPEED_PID_IDENT_LOW_PWM_NO_MOTION_LIMIT 120U
#endif
#ifdef SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT
#ifdef SPEED_PID_HYBRID_SPEED_VARIANT
#ifdef SPEED_PID_HYBRID_SAFE_VARIANT
#define SPEED_PID_FF_FORWARD_PHASE 80U
#define SPEED_PID_FF_PAUSE_PHASE 81U
#define SPEED_PID_FF_REVERSE_PHASE 82U
#define SPEED_PID_FF_LEVEL_MS 1500U
#define SPEED_PID_FF_PAUSE_MS 800U
#define SPEED_PID_FF_LEVEL_COUNT 4U
#else
#define SPEED_PID_FF_FORWARD_PHASE 70U
#define SPEED_PID_FF_PAUSE_PHASE 71U
#define SPEED_PID_FF_REVERSE_PHASE 72U
#define SPEED_PID_FF_LEVEL_MS 1500U
#define SPEED_PID_FF_PAUSE_MS 800U
#define SPEED_PID_FF_LEVEL_COUNT 6U
#endif
#elif defined(SPEED_PID_FEEDFORWARD_PI_VARIANT)
#define SPEED_PID_FF_FORWARD_PHASE 60U
#define SPEED_PID_FF_PAUSE_PHASE 61U
#define SPEED_PID_FF_REVERSE_PHASE 62U
#define SPEED_PID_FF_LEVEL_MS 1200U
#define SPEED_PID_FF_PAUSE_MS 800U
#define SPEED_PID_FF_LEVEL_COUNT 5U
#else
#define SPEED_PID_FF_FORWARD_PHASE 50U
#define SPEED_PID_FF_PAUSE_PHASE 51U
#define SPEED_PID_FF_REVERSE_PHASE 52U
#define SPEED_PID_FF_LEVEL_MS 1500U
#define SPEED_PID_FF_PAUSE_MS 800U
#define SPEED_PID_FF_LEVEL_COUNT 3U
#endif
#endif
#ifndef SPEED_PID_PIVOT_INNER_RATIO
#define SPEED_PID_PIVOT_INNER_RATIO 0.22f
#endif
#ifndef SPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS
#define SPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS 15.0f
#endif
#ifndef SPEED_PID_SINGLE_SIDE_PHASE
#define SPEED_PID_SINGLE_SIDE_PHASE 350U
#endif
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
/* PB3直线必须保持Mode73已验证的温和航向参数；PB4转向才使用工程宏中
 * 更高扭矩的0.4/0.2角速度PI和25 counts差速上限。 */
#define SPEED_PID_BUTTON_STRAIGHT_ANGLE_TOLERANCE_MDEG 150L
#define SPEED_PID_BUTTON_STRAIGHT_ANGLE_KP             2.0f
#define SPEED_PID_BUTTON_STRAIGHT_ANGLE_MAX_RATE_MDPS  2000L
#define SPEED_PID_BUTTON_STRAIGHT_YAW_KP               2.0f
#define SPEED_PID_BUTTON_STRAIGHT_YAW_KI               1.0f
#define SPEED_PID_BUTTON_STRAIGHT_YAW_INTEGRAL_LIMIT   3.0f
#define SPEED_PID_BUTTON_STRAIGHT_YAW_INTEGRAL_ZONE    2.0f
#define SPEED_PID_BUTTON_STRAIGHT_YAW_MAX_DIFF         9.0f
#define SPEED_PID_BUTTON_STRAIGHT_YAW_FF_PER_DPS       1.5f

enum
{
  /* PB4路线：前进2 m、左转90度、前进2 m，再严格按相反动作退回。 */
  SPEED_PID_BUTTON_ROUTE_FORWARD_1 = 350U,
  SPEED_PID_BUTTON_ROUTE_PAUSE_1 = 351U,
  SPEED_PID_BUTTON_ROUTE_TURN_LEFT = 352U,
  SPEED_PID_BUTTON_ROUTE_PAUSE_2 = 353U,
  SPEED_PID_BUTTON_ROUTE_FORWARD_2 = 354U,
  SPEED_PID_BUTTON_ROUTE_PAUSE_3 = 355U,
  SPEED_PID_BUTTON_ROUTE_REVERSE_2 = 356U,
  SPEED_PID_BUTTON_ROUTE_PAUSE_4 = 357U,
  SPEED_PID_BUTTON_ROUTE_TURN_RIGHT_REVERSE = 358U,
  SPEED_PID_BUTTON_ROUTE_PAUSE_5 = 359U,
  SPEED_PID_BUTTON_ROUTE_REVERSE_1 = 360U,
  /* Mode76隔离测试：四轮倒车，车体从顶视图逆时针左转。 */
  SPEED_PID_BUTTON_REVERSE_LEFT_TEST = 370U
};
static uint32_t s_button_route_phase_started_ms;

static bool ButtonRouteIsSelected(void)
{
  return g_speed_pid_button_action ==
      SPEED_PID_BUTTON_ACTION_ROUTE_2M_L_RETURN;
}

static bool ButtonRouteIsTurning(void)
{
  return ButtonRouteIsSelected() &&
      ((g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_TURN_LEFT) ||
       (g_speed_pid_pivot_phase ==
        SPEED_PID_BUTTON_ROUTE_TURN_RIGHT_REVERSE) ||
       (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_REVERSE_LEFT_TEST));
}

static bool ButtonRouteIsReverseMotion(void)
{
  return ButtonRouteIsSelected() &&
      ((g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_REVERSE_2) ||
       (g_speed_pid_pivot_phase ==
        SPEED_PID_BUTTON_ROUTE_TURN_RIGHT_REVERSE) ||
       (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_REVERSE_LEFT_TEST) ||
       (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_REVERSE_1));
}

static bool ButtonRouteIsPause(void)
{
  return ButtonRouteIsSelected() &&
      ((g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_PAUSE_1) ||
       (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_PAUSE_2) ||
       (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_PAUSE_3) ||
       (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_PAUSE_4) ||
       (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_PAUSE_5));
}
#endif

volatile MotorFourSpeedPidState g_speed_pid_state = SPEED_PID_WAITING_IMU;
volatile uint32_t g_speed_pid_elapsed_ms = 0U;
volatile int32_t g_speed_pid_encoder[4] = {0, 0, 0, 0};
volatile int32_t g_speed_pid_delta[4] = {0, 0, 0, 0};
volatile int32_t g_speed_pid_speed_x100[4] = {0, 0, 0, 0};
volatile int32_t g_speed_pid_raw_speed_x100[4] = {0, 0, 0, 0};
volatile uint16_t g_speed_pid_pwm[4] = {0U, 0U, 0U, 0U};
volatile int32_t g_speed_pid_left_target_x100 = SPEED_PID_LEFT_TARGET_X100;
volatile int32_t g_speed_pid_right_target_x100 = SPEED_PID_RIGHT_TARGET_X100;
volatile int32_t g_speed_pid_yaw_filtered_mdps = 0L;
volatile int32_t g_speed_pid_yaw_target_mdps = SPEED_PID_YAW_TARGET_MDPS;
volatile int32_t g_speed_pid_yaw_difference_x100 = 0L;
volatile int32_t g_speed_pid_yaw_integral_x100 = 0L;
volatile int32_t g_speed_pid_angle_target_mdeg = SPEED_PID_ANGLE_TARGET_MDEG;
volatile int32_t g_speed_pid_angle_relative_mdeg = 0L;
volatile uint16_t g_speed_pid_pivot_phase = 0U;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
volatile MotorFourSpeedPidButtonAction g_speed_pid_button_action =
    SPEED_PID_BUTTON_ACTION_NONE;
volatile uint32_t g_speed_pid_stage_completed_count = 0U;
#endif
volatile uint32_t g_speed_pid_invalid_m1 = 0U;
volatile uint32_t g_speed_pid_invalid_m3 = 0U;
volatile int32_t g_speed_pid_distance_target_counts = 0L;
volatile int32_t g_speed_pid_distance_progress_counts = 0L;
volatile int32_t g_speed_pid_distance_remaining_counts = 0L;
volatile int32_t g_speed_pid_profile_target_x100 = 0L;
#if defined(SPEED_PID_RDK_ACTIVE_VARIANT) || \
    defined(SPEED_PID_ENCODER_HEADING_HOLD_VARIANT)
volatile int32_t g_speed_pid_processed_yaw_mdeg = 0L;
volatile int32_t g_speed_pid_processed_yaw_rate_mdps = 0L;
volatile int32_t g_speed_pid_processed_yaw_bias_mdps = 0L;
volatile uint16_t g_speed_pid_processed_yaw_confidence_x1000 = 0U;
volatile uint8_t g_speed_pid_processed_yaw_control_enabled = 0U;
#endif
#ifdef SPEED_PID_IMU_SIDESLIP_VARIANT
volatile int32_t g_speed_pid_lateral_accel_mg = 0L;
volatile int32_t g_speed_pid_lateral_bias_mg = 0L;
volatile int32_t g_speed_pid_lateral_residual_mg = 0L;
volatile int32_t g_speed_pid_roll_gravity_lateral_mg = 0L;
volatile int32_t g_speed_pid_lateral_velocity_mm_s = 0L;
volatile int32_t g_speed_pid_sideslip_angle_mdeg = 0L;
volatile int32_t g_speed_pid_suggested_heading_mdeg =
    SPEED_PID_SIDESLIP_BASE_HEADING_MDEG;
volatile uint8_t g_speed_pid_sideslip_observation_active = 0U;
volatile int8_t g_speed_pid_sideslip_direction = 0;
volatile uint32_t g_speed_pid_sideslip_consistent_ms = 0U;
#ifdef SPEED_PID_IMU_SIDESLIP_ACTIVE_VARIANT
volatile uint8_t g_speed_pid_sideslip_control_enabled = 1U;
#else
volatile uint8_t g_speed_pid_sideslip_control_enabled = 0U;
#endif
#endif

#ifdef SPEED_PID_SINGLE_SIDE_LEFT_VARIANT
static void SetSingleSideLeftOnlyDirections(void)
{
  /* 小半径左转：左侧M1/M3方向脚全低，只有右侧M2/M4向前。
   * 明确禁止恢复已经发生过堵转的左右反转原地方案。 */
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);
}
#endif

static PidController s_pid[4];
static GPIO_PinState s_start_sampled;
static GPIO_PinState s_start_stable;
static uint32_t s_start_changed_ms;
static bool s_start_pressed_edge;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
static GPIO_PinState s_red_sampled;
static GPIO_PinState s_red_stable;
static uint32_t s_red_changed_ms;
static bool s_red_pressed_edge;
#endif
static uint32_t s_run_started_ms;
static uint32_t s_last_control_ms;
static uint32_t s_stall_window_ms;
static int32_t s_run_start[4];
static int32_t s_previous_raw[4];
static int32_t s_forward_counts[4];
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
static float s_remote_expected_counts[4];
#endif
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
static bool s_rdk_link_ready;
#ifdef SPEED_PID_REMOTE_AUTO_ARM_VARIANT
static uint32_t s_remote_auto_arm_ready_ms;
#endif
static int16_t s_rdk_requested_linear_mm_s;
static int16_t s_rdk_requested_angular_ddeg_s;
static float s_rdk_applied_base_counts;
static int32_t s_rdk_applied_yaw_mdps;
/* 方向脚按车体运动方向记录：1前进、-1倒车。换向先断PWM并留200 ms死区。 */
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
static int8_t s_rdk_drive_direction;
#endif
static uint32_t s_rdk_direction_ready_ms;
static bool s_rdk_distance_active;
static uint16_t s_rdk_distance_motion_id;
static uint16_t s_rdk_distance_mm;
static uint16_t s_rdk_distance_speed_mm_s;
static uint32_t s_rdk_distance_started_ms;
static int32_t s_rdk_distance_start[4];
static DistanceProfileController s_rdk_distance_profile;
static SCurveVelocityProfile s_rdk_velocity_profile;
static ProcessedImuYaw s_rdk_processed_yaw;
static const SCurveVelocityProfileConfig s_rdk_velocity_profile_config =
    {SPEED_PID_RDK_S_CURVE_MAX_ACCELERATION,
     SPEED_PID_RDK_S_CURVE_MAX_JERK};
#endif
#ifdef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
static ProcessedImuYaw s_offline_processed_yaw;
#endif
#ifdef SPEED_PID_HYBRID_SPEED_VARIANT
static HybridSpeedEstimator s_speed_estimator[4];
static const HybridSpeedEstimatorConfig s_speed_estimator_config =
    {20U, 100U, 200U, 3, 1.0f};
#endif
static uint16_t s_m2_counter;
static uint16_t s_m4_counter;
static volatile uint8_t s_m1_previous_ab;
static volatile uint8_t s_m3_previous_ab;
static volatile bool s_software_encoders_ready;
#ifdef SPEED_PID_DISTANCE_VARIANT
static DistanceProfileController s_distance_profile;
static bool s_distance_slowdown_started;
#endif
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
static SCurveVelocityProfile s_velocity_profile;
static const SCurveVelocityProfileConfig s_velocity_profile_config =
    {SPEED_PID_S_CURVE_MAX_ACCELERATION, SPEED_PID_S_CURVE_MAX_JERK};
#endif

#ifdef SPEED_PID_FORWARD_REVERSE_VARIANT
enum
{
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
  SPEED_PID_SEQUENCE_FORWARD = 90U,
  SPEED_PID_SEQUENCE_PAUSE = 91U,
  SPEED_PID_SEQUENCE_REVERSE = 92U
#else
  SPEED_PID_SEQUENCE_FORWARD = 1U,
  SPEED_PID_SEQUENCE_PAUSE = 2U,
  SPEED_PID_SEQUENCE_REVERSE = 3U
#endif
};
static uint32_t s_sequence_phase_started_ms;
#endif

#ifdef SPEED_PID_ARC_RETURN_VARIANT
enum
{
  /* 独立编号便于RDK日志明确区分前进圆弧、静止和倒车圆弧。 */
  SPEED_PID_ARC_RETURN_FORWARD = 330U,
  SPEED_PID_ARC_RETURN_PAUSE = 331U,
  SPEED_PID_ARC_RETURN_REVERSE = 332U
};
static uint32_t s_arc_return_phase_started_ms;
#endif

#ifdef SPEED_PID_L_PATH_VARIANT
enum
{
  SPEED_PID_L_PATH_FORWARD_1 = 1U,
  SPEED_PID_L_PATH_PAUSE_1 = 2U,
  SPEED_PID_L_PATH_TURN_LEFT = 3U,
  SPEED_PID_L_PATH_PAUSE_2 = 4U,
  SPEED_PID_L_PATH_FORWARD_2 = 5U,
  SPEED_PID_L_PATH_PAUSE_3 = 6U,
  SPEED_PID_L_PATH_REVERSE_2 = 7U,
  SPEED_PID_L_PATH_PAUSE_4 = 8U,
  SPEED_PID_L_PATH_TURN_RIGHT = 9U,
  SPEED_PID_L_PATH_PAUSE_5 = 10U,
  SPEED_PID_L_PATH_REVERSE_1 = 11U
};
static uint32_t s_l_path_phase_started_ms;
#endif

#ifdef SPEED_PID_IDENTIFICATION_VARIANT
static uint16_t s_identification_pwm;
static uint32_t s_identification_step_started_ms;
#endif
#ifdef SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT
#ifdef SPEED_PID_HYBRID_SPEED_VARIANT
#ifdef SPEED_PID_HYBRID_SAFE_VARIANT
static const float s_feedforward_targets[SPEED_PID_FF_LEVEL_COUNT] =
    {15.0f, 6.0f, 3.0f, 0.0f};
#else
static const float s_feedforward_targets[SPEED_PID_FF_LEVEL_COUNT] =
    {15.0f, 6.0f, 3.0f, 2.0f, 1.0f, 0.0f};
#endif
#elif defined(SPEED_PID_FEEDFORWARD_PI_VARIANT)
static const float s_feedforward_targets[SPEED_PID_FF_LEVEL_COUNT] =
    {15.0f, 30.0f, 50.0f, 30.0f, 15.0f};
#else
static const float s_feedforward_targets[SPEED_PID_FF_LEVEL_COUNT] =
    {15.0f, 30.0f, 50.0f};
#endif
static uint8_t s_feedforward_level;
static uint32_t s_feedforward_step_started_ms;
#endif

/* 顺序固定为M1左后、M2右后、M3左前、M4右前。 */
static float s_target_counts[4] =
{
  SPEED_PID_LEFT_TARGET_COUNTS,
  SPEED_PID_RIGHT_TARGET_COUNTS,
  SPEED_PID_LEFT_TARGET_COUNTS,
  SPEED_PID_RIGHT_TARGET_COUNTS
};

#ifdef SPEED_PID_YAW_RATE_VARIANT
static YawRateController s_yaw_rate_controller;
#endif
#ifdef SPEED_PID_YAW_ANGLE_VARIANT
static YawAngleController s_yaw_angle_controller;
static int32_t s_yaw_start_mdeg;
#ifndef SPEED_PID_HEADING_HOLD_VARIANT
static bool s_taper_integral_released;
#endif

#ifdef SPEED_PID_IMU_SIDESLIP_VARIANT
static ImuSideslipObserver s_sideslip_observer;
static uint32_t s_sideslip_last_bias_sample_tick;
static const ImuSideslipObserverConfig s_sideslip_observer_config =
{
  SPEED_PID_SIDESLIP_COUNTS_PER_MM,
  SPEED_PID_SIDESLIP_ACCEL_FILTER_ALPHA,
  SPEED_PID_SIDESLIP_BIAS_FILTER_ALPHA,
  SPEED_PID_SIDESLIP_ACCEL_DEADZONE_MG,
  SPEED_PID_SIDESLIP_VELOCITY_LEAK_TIME_S,
  SPEED_PID_SIDESLIP_MAX_VELOCITY_MM_S,
  SPEED_PID_SIDESLIP_MIN_FORWARD_MM_S,
  SPEED_PID_SIDESLIP_VELOCITY_DEADZONE_MM_S,
  SPEED_PID_SIDESLIP_CONFIRMATION_MS,
  SPEED_PID_SIDESLIP_ADAPT_GAIN_MDEG_S_PER_MM_S,
  SPEED_PID_SIDESLIP_BASE_HEADING_MDEG,
  SPEED_PID_SIDESLIP_MIN_HEADING_MDEG,
  SPEED_PID_SIDESLIP_MAX_HEADING_MDEG,
  SPEED_PID_SIDESLIP_HEADING_SLEW_MDEG_S,
  SPEED_PID_SIDESLIP_RUNNING_BIAS_ALPHA,
  SPEED_PID_SIDESLIP_RUNNING_BIAS_LIMIT_MG,
  SPEED_PID_SIDESLIP_ROLL_CORRECTION_ALPHA
};
#endif
#endif

static void SetLeftRightTargets(float left_target, float right_target)
{
  s_target_counts[0] = left_target;
  s_target_counts[1] = right_target;
  s_target_counts[2] = left_target;
  s_target_counts[3] = right_target;
  g_speed_pid_left_target_x100 = (int32_t)(left_target * 100.0f);
  g_speed_pid_right_target_x100 = (int32_t)(right_target * 100.0f);
}

#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
static bool RdkProcessedYawAdaptationAllowed(void)
{
  int32_t absolute_speed_x100[4];
  int32_t left_x100;
  int32_t right_x100;
  int32_t mean_x100;
  int32_t mismatch_x100;
  uint16_t maximum_pwm = 0U;
  bool stationary = true;
  unsigned int index;

  if (!g_onboard_imu_test_sample.valid ||
      (g_onboard_imu_test_state != ONBOARD_IMU_TEST_READY) ||
      (g_onboard_imu_test_sample.accel_cal_norm_mg < 850L) ||
      (g_onboard_imu_test_sample.accel_cal_norm_mg > 1150L) ||
      (s_rdk_requested_angular_ddeg_s != 0) ||
      (s_rdk_applied_yaw_mdps > 300L) ||
      (s_rdk_applied_yaw_mdps < -300L))
  {
    return false;
  }

  for (index = 0U; index < 4U; ++index)
  {
    absolute_speed_x100[index] = g_speed_pid_speed_x100[index];
    if (absolute_speed_x100[index] < 0L)
    {
      absolute_speed_x100[index] = -absolute_speed_x100[index];
    }
    if (absolute_speed_x100[index] > 200L) { stationary = false; }
    if (g_speed_pid_pwm[index] > maximum_pwm)
    {
      maximum_pwm = g_speed_pid_pwm[index];
    }
  }
  if (maximum_pwm > 234U) { return false; }
  if (stationary) { return true; }

  left_x100 = (absolute_speed_x100[0] + absolute_speed_x100[2]) / 2L;
  right_x100 = (absolute_speed_x100[1] + absolute_speed_x100[3]) / 2L;
  mean_x100 = (left_x100 + right_x100) / 2L;
  mismatch_x100 = left_x100 - right_x100;
  if (mismatch_x100 < 0L) { mismatch_x100 = -mismatch_x100; }

  return (mean_x100 >= 600L) &&
      ((mismatch_x100 * 100L) <= (mean_x100 * 4L));
}

void MotorFourSpeedPid_SetRdkLinkReady(bool ready)
{
  s_rdk_link_ready = ready;
}

void MotorFourSpeedPid_SetRdkCommand(int16_t linear_mm_s,
                                     int16_t angular_ddeg_s)
{
  bool starts_motion;

#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
  /* PB3模式只接受定距离帧，PB4模式由STM32本地角度闭环生成目标。
   * 常驻服务仍发送零速度帧喂运动看门狗，但普通速度帧无权改变动作。 */
  if ((linear_mm_s != 0) || (angular_ddeg_s != 0))
  {
    s_rdk_requested_linear_mm_s = 0;
    s_rdk_requested_angular_ddeg_s = 0;
    return;
  }
#endif

#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
  if ((linear_mm_s < -150) || (linear_mm_s > 300) ||
      (angular_ddeg_s < -400) || (angular_ddeg_s > 400) ||
      ((linear_mm_s == 0) && (angular_ddeg_s != 0)))
#else
  if ((linear_mm_s < 0) || (linear_mm_s > 300) ||
      (angular_ddeg_s < -50) || (angular_ddeg_s > 50) ||
      ((linear_mm_s == 0) && (angular_ddeg_s != 0)))
#endif
  {
    s_rdk_requested_linear_mm_s = 0;
    s_rdk_requested_angular_ddeg_s = 0;
    return;
  }

  starts_motion = (s_rdk_requested_linear_mm_s == 0) &&
      (linear_mm_s != 0);
  if ((linear_mm_s == 0) && (angular_ddeg_s == 0))
  {
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
    /* PB4路线的直线段也是本机创建的距离闭环。RDK常驻服务每50 ms
     * 发送零速度帧只为刷新运动看门狗，不能把该距离段取消。
     * PB3仍由RDK定距离帧控制，所以保留其原有零速度取消语义。 */
    if (!ButtonRouteIsSelected())
    {
      s_rdk_distance_active = false;
    }
#else
    s_rdk_distance_active = false;
#endif
  }
  s_rdk_requested_linear_mm_s = linear_mm_s;
  s_rdk_requested_angular_ddeg_s = angular_ddeg_s;

  if (starts_motion &&
      (g_speed_pid_state == SPEED_PID_RUNNING))
  {
    unsigned int index;

    /* PB3后允许RDK先发送零速度再开始动作。堵转窗口必须从首个非零
     * 命令重新计时；否则零速等待已经消耗的时间会让斜坡刚起步约
     * 200 ms就按完整600 ms门槛误报M1堵转。这里只重启计时和进展，
     * 不修改600 ms、10%或至少20计数的真实堵转保护。 */
    s_stall_window_ms = HAL_GetTick();
    for (index = 0U; index < 4U; ++index)
    {
      s_forward_counts[index] = 0;
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
      s_remote_expected_counts[index] = 0.0f;
#endif
    }
  }
}

static void BeginRdkDistanceProfile(uint16_t distance_mm,
                                    uint16_t maximum_speed_mm_s,
                                    uint16_t phase)
{
  unsigned int index;
  int32_t target_counts;
  int32_t slowdown_counts;
  float cruise_speed_counts;

  target_counts = (int32_t)(((uint32_t)distance_mm * 7067U + 500U) / 1000U);
  cruise_speed_counts =
      (float)maximum_speed_mm_s * SPEED_PID_RDK_COUNTS_PER_MM *
      ((float)SPEED_PID_SAMPLE_MS / 1000.0f);
  slowdown_counts = (int32_t)(
      cruise_speed_counts * cruise_speed_counts *
      SPEED_PID_RDK_DISTANCE_SLOWDOWN_FACTOR + 0.5f);
  if (slowdown_counts < 1000L) { slowdown_counts = 1000L; }
  if (slowdown_counts > target_counts) { slowdown_counts = target_counts; }

  s_rdk_distance_active = true;
  s_rdk_distance_started_ms = HAL_GetTick();
  s_rdk_requested_linear_mm_s = 0;
  s_rdk_requested_angular_ddeg_s = 0;
  s_rdk_applied_yaw_mdps = 0L;
  ProcessedImuYaw_ZeroRelativeYaw(&s_rdk_processed_yaw);
  g_speed_pid_processed_yaw_mdeg = 0L;
  g_speed_pid_processed_yaw_control_enabled = 1U;
  g_speed_pid_yaw_target_mdps = 0L;
  g_speed_pid_pivot_phase = phase;
  g_speed_pid_distance_target_counts = target_counts;
  g_speed_pid_distance_progress_counts = 0L;
  g_speed_pid_distance_remaining_counts = target_counts;
  g_speed_pid_profile_target_x100 = 0L;
  DistanceProfileController_Init(
      &s_rdk_distance_profile, target_counts, slowdown_counts,
      SPEED_PID_RDK_DISTANCE_ACCELERATION_MS,
      SPEED_PID_RDK_DISTANCE_MIN_SPEED_COUNTS, cruise_speed_counts);
  SCurveVelocityProfile_Init(&s_rdk_velocity_profile,
                             &s_rdk_velocity_profile_config, 0.0f);
  s_rdk_applied_base_counts = 0.0f;
  s_stall_window_ms = HAL_GetTick();
#ifdef SPEED_PID_YAW_RATE_VARIANT
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
  YawRateController_Init(&s_yaw_rate_controller,
                         0.0f,
                         0.0f,
                         SPEED_PID_BUTTON_STRAIGHT_YAW_KP,
                         SPEED_PID_BUTTON_STRAIGHT_YAW_KI,
                         SPEED_PID_BUTTON_STRAIGHT_YAW_INTEGRAL_LIMIT,
                         SPEED_PID_BUTTON_STRAIGHT_YAW_INTEGRAL_ZONE,
                         SPEED_PID_BUTTON_STRAIGHT_YAW_MAX_DIFF,
                         SPEED_PID_YAW_FILTER_ALPHA);
#else
  YawRateController_Init(&s_yaw_rate_controller,
                         0.0f,
                         0.0f,
                         SPEED_PID_YAW_KP_COUNTS_PER_DPS,
                         SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND,
                         SPEED_PID_YAW_INTEGRAL_LIMIT,
                         SPEED_PID_YAW_INTEGRAL_ZONE_DPS,
                         SPEED_PID_YAW_MAX_DIFF_COUNTS,
                         SPEED_PID_YAW_FILTER_ALPHA);
#endif
#endif
#ifdef SPEED_PID_YAW_ANGLE_VARIANT
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
  YawAngleController_Init(&s_yaw_angle_controller,
                          0L,
                          SPEED_PID_BUTTON_STRAIGHT_ANGLE_TOLERANCE_MDEG,
                          SPEED_PID_BUTTON_STRAIGHT_ANGLE_KP,
                          SPEED_PID_BUTTON_STRAIGHT_ANGLE_MAX_RATE_MDPS);
#else
  YawAngleController_Init(&s_yaw_angle_controller,
                          0L,
                          SPEED_PID_ANGLE_TOLERANCE_MDEG,
                          SPEED_PID_ANGLE_KP_MDPS_PER_MDEG,
                          SPEED_PID_ANGLE_MAX_RATE_MDPS);
#endif
  s_yaw_start_mdeg = g_onboard_imu_test_yaw_mdeg;
  g_speed_pid_angle_target_mdeg = 0L;
  g_speed_pid_angle_relative_mdeg = 0L;
#ifndef SPEED_PID_HEADING_HOLD_VARIANT
  s_taper_integral_released = false;
#endif
#endif
  for (index = 0U; index < 4U; ++index)
  {
    s_rdk_distance_start[index] = g_speed_pid_encoder[index];
    s_previous_raw[index] = g_speed_pid_encoder[index];
    s_forward_counts[index] = 0L;
    g_speed_pid_speed_x100[index] = 0L;
    g_speed_pid_raw_speed_x100[index] = 0L;
    PidController_Reset(&s_pid[index]);
#ifdef SPEED_PID_HYBRID_SPEED_VARIANT
    HybridSpeedEstimator_Init(&s_speed_estimator[index],
                              &s_speed_estimator_config);
#endif
  }
}

bool MotorFourSpeedPid_SetRdkDistanceCommand(uint16_t motion_id,
                                             uint16_t distance_mm,
                                             uint16_t maximum_speed_mm_s)
{
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
  if (g_speed_pid_button_action != SPEED_PID_BUTTON_ACTION_STRAIGHT_4M)
  {
    return false;
  }
#endif

  if ((motion_id == 0U) || (distance_mm < 1U) || (distance_mm > 4000U) ||
      (maximum_speed_mm_s < 80U) || (maximum_speed_mm_s > 300U) ||
      (g_speed_pid_state != SPEED_PID_RUNNING))
  {
    return false;
  }

  if (s_rdk_distance_active)
  {
    return (motion_id == s_rdk_distance_motion_id) &&
        (distance_mm == s_rdk_distance_mm) &&
        (maximum_speed_mm_s == s_rdk_distance_speed_mm_s);
  }

  s_rdk_distance_motion_id = motion_id;
  s_rdk_distance_mm = distance_mm;
  s_rdk_distance_speed_mm_s = maximum_speed_mm_s;
  BeginRdkDistanceProfile(distance_mm, maximum_speed_mm_s,
                          SPEED_PID_RDK_DISTANCE_PHASE);
  return true;
}
#endif

#ifdef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
static bool OfflineProcessedYawAdaptationAllowed(void)
{
  int32_t absolute_speed_x100[4];
  int32_t left_x100;
  int32_t right_x100;
  int32_t mean_x100;
  int32_t mismatch_x100;
  uint16_t maximum_pwm = 0U;
  bool stationary = true;
  unsigned int index;

  if (!g_onboard_imu_test_sample.valid ||
      (g_onboard_imu_test_state != ONBOARD_IMU_TEST_READY) ||
      (g_onboard_imu_test_sample.accel_cal_norm_mg < 850L) ||
      (g_onboard_imu_test_sample.accel_cal_norm_mg > 1150L) ||
      (g_speed_pid_yaw_target_mdps > 300L) ||
      (g_speed_pid_yaw_target_mdps < -300L))
  {
    return false;
  }
  for (index = 0U; index < 4U; ++index)
  {
    absolute_speed_x100[index] = g_speed_pid_speed_x100[index];
    if (absolute_speed_x100[index] < 0L)
    {
      absolute_speed_x100[index] = -absolute_speed_x100[index];
    }
    if (absolute_speed_x100[index] > 200L) { stationary = false; }
    if (g_speed_pid_pwm[index] > maximum_pwm)
    {
      maximum_pwm = g_speed_pid_pwm[index];
    }
  }
  if (maximum_pwm > 234U) { return false; }
  if (stationary) { return true; }
  left_x100 = (absolute_speed_x100[0] + absolute_speed_x100[2]) / 2L;
  right_x100 = (absolute_speed_x100[1] + absolute_speed_x100[3]) / 2L;
  mean_x100 = (left_x100 + right_x100) / 2L;
  mismatch_x100 = left_x100 - right_x100;
  if (mismatch_x100 < 0L) { mismatch_x100 = -mismatch_x100; }
  return (mean_x100 >= 600L) &&
      ((mismatch_x100 * 100L) <= (mean_x100 * 4L));
}
#endif

#if defined(SPEED_PID_SIDESLIP_DISTANCE_FLOOR_VARIANT) || \
    defined(SPEED_PID_DISTANCE_HEADING_SCHEDULE_VARIANT)
static int32_t CalculateDistanceHeadingSchedule(void)
{
  int32_t scheduled_heading_mdeg;
  int32_t schedule_progress_counts;
  int32_t schedule_span_counts;
  int32_t schedule_heading_span_mdeg;

  scheduled_heading_mdeg = SPEED_PID_SIDESLIP_BASE_HEADING_MDEG;
  schedule_progress_counts = g_speed_pid_distance_progress_counts -
      SPEED_PID_SIDESLIP_FLOOR_START_COUNTS;
  schedule_span_counts = SPEED_PID_SIDESLIP_FLOOR_FULL_COUNTS -
      SPEED_PID_SIDESLIP_FLOOR_START_COUNTS;
  schedule_heading_span_mdeg = SPEED_PID_SIDESLIP_MAX_HEADING_MDEG -
      SPEED_PID_SIDESLIP_BASE_HEADING_MDEG;

  if ((schedule_progress_counts <= 0L) || (schedule_span_counts <= 0L))
  {
    return scheduled_heading_mdeg;
  }
  if (schedule_progress_counts >= schedule_span_counts)
  {
    return SPEED_PID_SIDESLIP_MAX_HEADING_MDEG;
  }
  scheduled_heading_mdeg += (int32_t)(
      ((int64_t)schedule_progress_counts *
       (int64_t)schedule_heading_span_mdeg) /
      (int64_t)schedule_span_counts);
  return scheduled_heading_mdeg;
}
#endif

static const int8_t s_quadrature_delta[16] =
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
  if ((idr & pin_a) != 0U) { state |= 2U; }
  if ((idr & pin_b) != 0U) { state |= 1U; }
  return state;
}

static void DecodeEncoder(volatile uint8_t *previous,
                          uint8_t current,
                          volatile int32_t *total,
                          volatile uint32_t *invalid)
{
  uint8_t transition;
  int8_t step;
  if (current == *previous) { return; }
  transition = (uint8_t)((*previous << 2) | current);
  step = s_quadrature_delta[transition];
  if (step == 0) { ++(*invalid); }
  else { *total += step; }
  *previous = current;
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
  if (!s_software_encoders_ready) { return; }
  if ((pin == ENC1_A_Pin) || (pin == ENC1_B_Pin))
  {
    DecodeEncoder(&s_m1_previous_ab,
                  ReadAb(ENC1_A_GPIO_Port, ENC1_A_Pin, ENC1_B_Pin),
                  &g_speed_pid_encoder[0], &g_speed_pid_invalid_m1);
  }
  else if ((pin == ENC3_A_Pin) || (pin == ENC3_B_Pin))
  {
    DecodeEncoder(&s_m3_previous_ab,
                  ReadAb(ENC3_A_GPIO_Port, ENC3_A_Pin, ENC3_B_Pin),
                  &g_speed_pid_encoder[2], &g_speed_pid_invalid_m3);
  }
}

#if !defined(SPEED_PID_IDENTIFICATION_VARIANT) && \
    (!defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT) || \
     defined(SPEED_PID_FEEDFORWARD_PI_VARIANT))
static uint16_t LimitPwm(float value)
{
  uint16_t pwm_limit = SPEED_PID_MAX_PWM_COUNTS;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
  if ((g_speed_pid_state == SPEED_PID_RUNNING) &&
      ButtonRouteIsTurning())
  {
    pwm_limit = SPEED_PID_BUTTON_TURN_MAX_PWM_COUNTS;
  }
#endif
  if (value <= 0.0f) { return 0U; }
  if (value >= (float)pwm_limit)
  {
    return pwm_limit;
  }
  return (uint16_t)(value + 0.5f);
}
#endif

static void WritePwm(unsigned int index, uint16_t pwm)
{
  static TIM_HandleTypeDef *const timers[4] = {&htim5, &htim2, &htim3, &htim3};
  static const uint32_t channels[4] =
      {TIM_CHANNEL_1, TIM_CHANNEL_1, TIM_CHANNEL_1, TIM_CHANNEL_4};
  __HAL_TIM_SET_COMPARE(timers[index], channels[index], pwm);
  g_speed_pid_pwm[index] = pwm;
}

static void StopOutputs(void)
{
  unsigned int index;
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
  /* PB3、急停、通信/运动看门狗、堵转和IMU故障都经这里立即断PWM。
   * 安全停车不得等待正常命令的S曲线减速，同时清掉曲线内部速度和加速度，
   * 防止故障后残留状态影响下一次上电/重新初始化。 */
  SCurveVelocityProfile_Stop(&s_rdk_velocity_profile);
  s_rdk_applied_base_counts = 0.0f;
  s_rdk_applied_yaw_mdps = 0L;
  s_rdk_distance_active = false;
  g_speed_pid_processed_yaw_control_enabled = 0U;
#endif
#ifdef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
  g_speed_pid_processed_yaw_control_enabled = 0U;
#endif
  for (index = 0U; index < 4U; ++index)
  {
    WritePwm(index, 0U);
    PidController_Reset(&s_pid[index]);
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

#ifndef SPEED_PID_PIVOT_LEFT_VARIANT
#if !defined(SPEED_PID_REVERSE_DISTANCE_VARIANT) && \
    (!defined(SPEED_PID_SINGLE_SIDE_LEFT_VARIANT) || \
     defined(SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT))
static void SetForwardDirections(void)
{
  /* 2026-08-18实测前进：左侧M1/M3方向A，右侧M2/M4方向B。 */
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);
}
#endif

#if defined(SPEED_PID_REVERSE_DISTANCE_VARIANT) || \
    defined(SPEED_PID_FORWARD_REVERSE_VARIANT) || \
    defined(SPEED_PID_IDENTIFICATION_VARIANT) || \
    defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT) || \
    defined(SPEED_PID_L_PATH_VARIANT) || \
    defined(SPEED_PID_ARC_RETURN_VARIANT) || \
    defined(SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT) || \
    defined(SPEED_PID_CONTINUOUS_REMOTE_VARIANT)
static void SetReverseDirections(void)
{
  /* 反向驱动必须逐轮翻转前进电平，不能假设左右电机接线相同。 */
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
}
#endif

#ifdef SPEED_PID_L_PATH_VARIANT
static void SetSingleSideLeftTurnDirections(void)
{
  /* 左侧M1/M3主动停轮且方向脚全低；右侧M2/M4保持前进。 */
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);
}

static void SetSingleSideReturnTurnDirections(void)
{
  /* 严格逆向复现第一次左转：左侧M1/M3仍作为支点停轮，
   * 第一次向前驱动的右侧M2/M4改为后退，沿同一圆弧转回。 */
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
}
#endif
#endif

#if defined(SPEED_PID_L_PATH_VARIANT) || \
    defined(SPEED_PID_ARC_RETURN_VARIANT) || \
    defined(SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT)
static void UpdateHardwareEncoders(void);
#endif

#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
static void BeginButtonRouteDistance(uint32_t now,
                                     uint16_t phase,
                                     bool reverse)
{
  UpdateHardwareEncoders();
  StopOutputs();
  if (reverse)
  {
    SetReverseDirections();
  }
  else
  {
    SetForwardDirections();
  }
  s_rdk_distance_motion_id = 0U;
  s_rdk_distance_mm = SPEED_PID_BUTTON_ROUTE_DISTANCE_MM;
  s_rdk_distance_speed_mm_s = SPEED_PID_BUTTON_ROUTE_SPEED_MM_S;
  s_button_route_phase_started_ms = now;
  SetLeftRightTargets(0.0f, 0.0f);
  BeginRdkDistanceProfile(SPEED_PID_BUTTON_ROUTE_DISTANCE_MM,
                          SPEED_PID_BUTTON_ROUTE_SPEED_MM_S,
                          phase);
}

static void BeginButtonRouteTurn(uint32_t now, bool return_in_reverse)
{
  unsigned int index;
  int32_t angle_target_mdeg;
#ifdef SPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT
  PwmFeedforwardDirection feedforward_direction;
#endif

  UpdateHardwareEncoders();
  StopOutputs();
  if (return_in_reverse)
  {
    SetReverseDirections();
#ifdef SPEED_PID_BUTTON_REVERSE_LEFT_TEST_VARIANT
    g_speed_pid_pivot_phase = SPEED_PID_BUTTON_REVERSE_LEFT_TEST;
    angle_target_mdeg = SPEED_PID_BUTTON_TURN_CONTROL_TARGET_MDEG;
#else
    g_speed_pid_pivot_phase =
        SPEED_PID_BUTTON_ROUTE_TURN_RIGHT_REVERSE;
    angle_target_mdeg = -SPEED_PID_BUTTON_TURN_CONTROL_TARGET_MDEG;
#endif
#ifdef SPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT
    feedforward_direction = PWM_FEEDFORWARD_REVERSE;
#endif
  }
  else
  {
    SetForwardDirections();
    g_speed_pid_pivot_phase = SPEED_PID_BUTTON_ROUTE_TURN_LEFT;
    angle_target_mdeg = SPEED_PID_BUTTON_TURN_CONTROL_TARGET_MDEG;
#ifdef SPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT
    feedforward_direction = PWM_FEEDFORWARD_FORWARD;
#endif
  }
  s_button_route_phase_started_ms = now;
  s_rdk_distance_active = false;
  s_rdk_requested_linear_mm_s = 0;
  s_rdk_requested_angular_ddeg_s = 0;
  s_yaw_start_mdeg = g_onboard_imu_test_yaw_mdeg;
  g_speed_pid_angle_target_mdeg = angle_target_mdeg;
  g_speed_pid_angle_relative_mdeg = 0L;
  YawAngleController_Init(&s_yaw_angle_controller,
                          angle_target_mdeg,
                          SPEED_PID_ANGLE_TOLERANCE_MDEG,
                          SPEED_PID_ANGLE_KP_MDPS_PER_MDEG,
                          SPEED_PID_ANGLE_MAX_RATE_MDPS);
  YawRateController_Init(&s_yaw_rate_controller,
                         0.0f,
                         0.0f,
                         SPEED_PID_YAW_KP_COUNTS_PER_DPS,
                         SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND,
                         SPEED_PID_YAW_INTEGRAL_LIMIT,
                         SPEED_PID_YAW_INTEGRAL_ZONE_DPS,
                         SPEED_PID_YAW_MAX_DIFF_COUNTS,
                         SPEED_PID_YAW_FILTER_ALPHA);
#ifndef SPEED_PID_HEADING_HOLD_VARIANT
  s_taper_integral_released = false;
#endif
#ifdef SPEED_PID_BUTTON_REVERSE_LEFT_TEST_VARIANT
  if (return_in_reverse)
  {
    /* 倒车左转时左侧是外侧轮、右侧是内侧轮。目标必须与Mode75
     * 倒车右转镜像，不能只改IMU角度符号而沿用左右速度。 */
    SetLeftRightTargets(SPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS,
                        SPEED_PID_BUTTON_TURN_INNER_SPEED_COUNTS);
  }
  else
  {
    SetLeftRightTargets(SPEED_PID_BUTTON_TURN_INNER_SPEED_COUNTS,
                        SPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS);
  }
#else
  SetLeftRightTargets(SPEED_PID_BUTTON_TURN_INNER_SPEED_COUNTS,
                      SPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS);
#endif
  g_speed_pid_yaw_target_mdps = (angle_target_mdeg < 0L) ?
      -SPEED_PID_ANGLE_MAX_RATE_MDPS : SPEED_PID_ANGLE_MAX_RATE_MDPS;
  g_speed_pid_yaw_filtered_mdps = 0L;
  g_speed_pid_yaw_difference_x100 = 0L;
  g_speed_pid_yaw_integral_x100 = 0L;
  s_last_control_ms = now;
  s_stall_window_ms = now;
  for (index = 0U; index < 4U; ++index)
  {
    PidController_Init(&s_pid[index], SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD,
                       -SPEED_PID_INTEGRAL_LIMIT, SPEED_PID_INTEGRAL_LIMIT,
                       -SPEED_PID_CORRECTION_LIMIT, SPEED_PID_CORRECTION_LIMIT);
    s_previous_raw[index] = g_speed_pid_encoder[index];
    s_forward_counts[index] = 0L;
    g_speed_pid_speed_x100[index] = 0L;
    g_speed_pid_raw_speed_x100[index] = 0L;
#ifdef SPEED_PID_HYBRID_SPEED_VARIANT
    HybridSpeedEstimator_Init(&s_speed_estimator[index],
                              &s_speed_estimator_config);
#endif
#ifdef SPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT
    WritePwm(index, LimitPwm(PwmFeedforwardModel_Calculate(
        (uint8_t)index, feedforward_direction,
        s_target_counts[index], SPEED_PID_MAX_PWM_COUNTS)));
#else
    WritePwm(index, LimitPwm(SPEED_PID_FEEDFORWARD_PWM));
#endif
  }
}

static void EnterButtonRoutePause(uint32_t now, uint16_t phase)
{
  StopOutputs();
  SetLeftRightTargets(0.0f, 0.0f);
  g_speed_pid_yaw_target_mdps = 0L;
  g_speed_pid_pivot_phase = phase;
  s_button_route_phase_started_ms = now;
  ++g_speed_pid_stage_completed_count;
}
#endif

#ifdef SPEED_PID_ARC_RETURN_VARIANT
static void BeginArcReturnReverse(uint32_t now)
{
  unsigned int index;

  /* 换向前锁存最后一批计数，然后强制停车并重新建立倒车基准。 */
  UpdateHardwareEncoders();
  StopOutputs();
  SetReverseDirections();
  g_speed_pid_pivot_phase = SPEED_PID_ARC_RETURN_REVERSE;
  s_arc_return_phase_started_ms = now;

  s_yaw_start_mdeg = g_onboard_imu_test_yaw_mdeg;
  g_speed_pid_angle_target_mdeg = -SPEED_PID_ANGLE_TARGET_MDEG;
  g_speed_pid_angle_relative_mdeg = 0L;
  YawAngleController_Init(&s_yaw_angle_controller,
                          -SPEED_PID_ANGLE_TARGET_MDEG,
                          SPEED_PID_ANGLE_TOLERANCE_MDEG,
                          SPEED_PID_ANGLE_KP_MDPS_PER_MDEG,
                          SPEED_PID_ANGLE_MAX_RATE_MDPS);
  YawRateController_Init(&s_yaw_rate_controller,
                         (float)-SPEED_PID_ANGLE_MAX_RATE_MDPS / 1000.0f,
                         -SPEED_PID_YAW_FEEDFORWARD_DIFF,
                         SPEED_PID_YAW_KP_COUNTS_PER_DPS,
                         SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND,
                         SPEED_PID_YAW_INTEGRAL_LIMIT,
                         SPEED_PID_YAW_INTEGRAL_ZONE_DPS,
                         SPEED_PID_YAW_MAX_DIFF_COUNTS,
                         SPEED_PID_YAW_FILTER_ALPHA);
  SetLeftRightTargets(SPEED_PID_TARGET_COUNTS, SPEED_PID_TARGET_COUNTS);
  g_speed_pid_yaw_target_mdps = -SPEED_PID_ANGLE_MAX_RATE_MDPS;
  g_speed_pid_yaw_filtered_mdps = 0L;
  g_speed_pid_yaw_difference_x100 = 0L;
  g_speed_pid_yaw_integral_x100 = 0L;
  s_taper_integral_released = false;

  s_last_control_ms = now;
  s_stall_window_ms = now;
  for (index = 0U; index < 4U; ++index)
  {
    PidController_Init(&s_pid[index], SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD,
                       -SPEED_PID_INTEGRAL_LIMIT, SPEED_PID_INTEGRAL_LIMIT,
                       -SPEED_PID_CORRECTION_LIMIT, SPEED_PID_CORRECTION_LIMIT);
    s_run_start[index] = g_speed_pid_encoder[index];
    s_previous_raw[index] = g_speed_pid_encoder[index];
    s_forward_counts[index] = 0L;
    g_speed_pid_delta[index] = 0L;
    g_speed_pid_speed_x100[index] = 0L;
    g_speed_pid_raw_speed_x100[index] = 0L;
#ifdef SPEED_PID_HYBRID_SPEED_VARIANT
    HybridSpeedEstimator_Init(&s_speed_estimator[index],
                              &s_speed_estimator_config);
#endif
#ifdef SPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT
    WritePwm(index, PwmFeedforwardModel_Calculate(
        (uint8_t)index, PWM_FEEDFORWARD_REVERSE,
        s_target_counts[index], SPEED_PID_MAX_PWM_COUNTS));
#else
    WritePwm(index, LimitPwm(SPEED_PID_FEEDFORWARD_PWM));
#endif
  }
}
#endif

#ifdef SPEED_PID_L_PATH_VARIANT

static void BeginLPathTurn(uint32_t now)
{
  unsigned int index;

  UpdateHardwareEncoders();
  StopOutputs();
  SetSingleSideLeftTurnDirections();
  g_speed_pid_pivot_phase = SPEED_PID_L_PATH_TURN_LEFT;
  s_l_path_phase_started_ms = now;

  s_yaw_start_mdeg = g_onboard_imu_test_yaw_mdeg;
  g_speed_pid_angle_target_mdeg = SPEED_PID_L_TURN_TARGET_MDEG;
  g_speed_pid_angle_relative_mdeg = 0L;
  YawAngleController_Init(&s_yaw_angle_controller,
                          SPEED_PID_L_TURN_TARGET_MDEG,
                          SPEED_PID_L_TURN_TOLERANCE_MDEG,
                          SPEED_PID_L_TURN_ANGLE_KP,
                          SPEED_PID_L_TURN_MAX_RATE_MDPS);
  YawRateController_Init(&s_yaw_rate_controller,
                         (float)SPEED_PID_L_TURN_MAX_RATE_MDPS / 1000.0f,
                         SPEED_PID_L_TURN_MAX_SPEED_COUNTS,
                         SPEED_PID_L_TURN_YAW_KP,
                         SPEED_PID_L_TURN_YAW_KI,
                         SPEED_PID_L_TURN_YAW_INTEGRAL_LIMIT,
                         SPEED_PID_L_TURN_YAW_INTEGRAL_ZONE_DPS,
                         SPEED_PID_L_TURN_MAX_SPEED_COUNTS,
                         SPEED_PID_YAW_FILTER_ALPHA);
  SetLeftRightTargets(0.0f, SPEED_PID_L_TURN_MAX_SPEED_COUNTS);
  g_speed_pid_yaw_target_mdps = SPEED_PID_L_TURN_MAX_RATE_MDPS;
  g_speed_pid_yaw_filtered_mdps = 0L;
  g_speed_pid_yaw_difference_x100 = 0L;
  g_speed_pid_yaw_integral_x100 = 0L;

  s_last_control_ms = now;
  s_stall_window_ms = now;
  for (index = 0U; index < 4U; ++index)
  {
    PidController_Init(&s_pid[index], SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD,
                       -SPEED_PID_INTEGRAL_LIMIT, SPEED_PID_INTEGRAL_LIMIT,
                       -SPEED_PID_CORRECTION_LIMIT, SPEED_PID_CORRECTION_LIMIT);
    s_run_start[index] = g_speed_pid_encoder[index];
    s_previous_raw[index] = g_speed_pid_encoder[index];
    s_forward_counts[index] = 0L;
    g_speed_pid_delta[index] = 0L;
    g_speed_pid_speed_x100[index] = 0L;
    if ((index == 1U) || (index == 3U))
    {
      WritePwm(index, LimitPwm(SPEED_PID_FEEDFORWARD_PWM));
    }
    else
    {
      WritePwm(index, 0U);
    }
  }
}

static void BeginLPathRightTurn(uint32_t now)
{
  unsigned int index;

  UpdateHardwareEncoders();
  StopOutputs();
  SetSingleSideReturnTurnDirections();
  g_speed_pid_pivot_phase = SPEED_PID_L_PATH_TURN_RIGHT;
  s_l_path_phase_started_ms = now;

  s_yaw_start_mdeg = g_onboard_imu_test_yaw_mdeg;
  g_speed_pid_angle_target_mdeg = -SPEED_PID_L_TURN_TARGET_MDEG;
  g_speed_pid_angle_relative_mdeg = 0L;
  YawAngleController_Init(&s_yaw_angle_controller,
                          -SPEED_PID_L_TURN_TARGET_MDEG,
                          SPEED_PID_L_TURN_TOLERANCE_MDEG,
                          SPEED_PID_L_TURN_ANGLE_KP,
                          SPEED_PID_L_TURN_MAX_RATE_MDPS);
  YawRateController_Init(&s_yaw_rate_controller,
                         (float)-SPEED_PID_L_TURN_MAX_RATE_MDPS / 1000.0f,
                         -SPEED_PID_L_TURN_MAX_SPEED_COUNTS,
                         SPEED_PID_L_TURN_YAW_KP,
                         SPEED_PID_L_TURN_YAW_KI,
                         SPEED_PID_L_TURN_YAW_INTEGRAL_LIMIT,
                         SPEED_PID_L_TURN_YAW_INTEGRAL_ZONE_DPS,
                         SPEED_PID_L_TURN_MAX_SPEED_COUNTS,
                         SPEED_PID_YAW_FILTER_ALPHA);
  SetLeftRightTargets(0.0f, SPEED_PID_L_TURN_MAX_SPEED_COUNTS);
  g_speed_pid_yaw_target_mdps = -SPEED_PID_L_TURN_MAX_RATE_MDPS;
  g_speed_pid_yaw_filtered_mdps = 0L;
  g_speed_pid_yaw_difference_x100 = 0L;
  g_speed_pid_yaw_integral_x100 = 0L;

  s_last_control_ms = now;
  s_stall_window_ms = now;
  for (index = 0U; index < 4U; ++index)
  {
    PidController_Init(&s_pid[index], SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD,
                       -SPEED_PID_INTEGRAL_LIMIT, SPEED_PID_INTEGRAL_LIMIT,
                       -SPEED_PID_CORRECTION_LIMIT, SPEED_PID_CORRECTION_LIMIT);
    s_run_start[index] = g_speed_pid_encoder[index];
    s_previous_raw[index] = g_speed_pid_encoder[index];
    s_forward_counts[index] = 0L;
    g_speed_pid_delta[index] = 0L;
    g_speed_pid_speed_x100[index] = 0L;
    if ((index == 1U) || (index == 3U))
    {
      WritePwm(index, LimitPwm(SPEED_PID_FEEDFORWARD_PWM));
    }
    else
    {
      WritePwm(index, 0U);
    }
  }
}

static void BeginLPathFinalForward(uint32_t now)
{
  unsigned int index;

  UpdateHardwareEncoders();
  StopOutputs();
  SetForwardDirections();
  g_speed_pid_pivot_phase = SPEED_PID_L_PATH_FORWARD_2;
  s_l_path_phase_started_ms = now;

  DistanceProfileController_Init(&s_distance_profile,
                                 SPEED_PID_DISTANCE_TARGET_COUNTS,
                                 SPEED_PID_DISTANCE_SLOWDOWN_COUNTS,
                                 SPEED_PID_DISTANCE_ACCELERATION_MS,
                                 SPEED_PID_DISTANCE_MIN_SPEED_COUNTS,
                                 SPEED_PID_TARGET_COUNTS);
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
  SCurveVelocityProfile_Init(&s_velocity_profile,
                             &s_velocity_profile_config,
                             SPEED_PID_DISTANCE_MIN_SPEED_COUNTS);
#endif
  s_distance_slowdown_started = false;
  g_speed_pid_distance_progress_counts = 0L;
  g_speed_pid_distance_remaining_counts = SPEED_PID_DISTANCE_TARGET_COUNTS;
  g_speed_pid_profile_target_x100 =
      (int32_t)(SPEED_PID_DISTANCE_MIN_SPEED_COUNTS * 100.0f);
  SetLeftRightTargets(SPEED_PID_DISTANCE_MIN_SPEED_COUNTS,
                      SPEED_PID_DISTANCE_MIN_SPEED_COUNTS);

  s_yaw_start_mdeg = g_onboard_imu_test_yaw_mdeg;
  g_speed_pid_angle_target_mdeg = SPEED_PID_ANGLE_TARGET_MDEG;
  g_speed_pid_angle_relative_mdeg = 0L;
  YawAngleController_Init(&s_yaw_angle_controller,
                          SPEED_PID_ANGLE_TARGET_MDEG,
                          SPEED_PID_ANGLE_TOLERANCE_MDEG,
                          SPEED_PID_ANGLE_KP_MDPS_PER_MDEG,
                          SPEED_PID_ANGLE_MAX_RATE_MDPS);
  YawRateController_Init(&s_yaw_rate_controller,
                         0.0f,
                         0.0f,
                         SPEED_PID_YAW_KP_COUNTS_PER_DPS,
                         SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND,
                         SPEED_PID_YAW_INTEGRAL_LIMIT,
                         SPEED_PID_YAW_INTEGRAL_ZONE_DPS,
                         SPEED_PID_YAW_MAX_DIFF_COUNTS,
                         SPEED_PID_YAW_FILTER_ALPHA);
  g_speed_pid_yaw_target_mdps = 0L;
  g_speed_pid_yaw_filtered_mdps = 0L;
  g_speed_pid_yaw_difference_x100 = 0L;
  g_speed_pid_yaw_integral_x100 = 0L;

  s_last_control_ms = now;
  s_stall_window_ms = now;
  for (index = 0U; index < 4U; ++index)
  {
    PidController_Init(&s_pid[index], SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD,
                       -SPEED_PID_INTEGRAL_LIMIT, SPEED_PID_INTEGRAL_LIMIT,
                       -SPEED_PID_CORRECTION_LIMIT, SPEED_PID_CORRECTION_LIMIT);
    s_run_start[index] = g_speed_pid_encoder[index];
    s_previous_raw[index] = g_speed_pid_encoder[index];
    s_forward_counts[index] = 0L;
    g_speed_pid_delta[index] = 0L;
    g_speed_pid_speed_x100[index] = 0L;
    g_speed_pid_raw_speed_x100[index] = 0L;
#ifdef SPEED_PID_HYBRID_SPEED_VARIANT
    HybridSpeedEstimator_Init(&s_speed_estimator[index],
                              &s_speed_estimator_config);
#endif
#ifdef SPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT
    WritePwm(index, PwmFeedforwardModel_Calculate(
        (uint8_t)index, PWM_FEEDFORWARD_REVERSE,
        SPEED_PID_DISTANCE_MIN_SPEED_COUNTS,
        SPEED_PID_MAX_PWM_COUNTS));
#else
    WritePwm(index, LimitPwm(SPEED_PID_FEEDFORWARD_PWM));
#endif
  }
}

static void BeginLPathReverse(uint32_t now, uint16_t phase)
{
  unsigned int index;

  UpdateHardwareEncoders();
  StopOutputs();
  SetReverseDirections();
  g_speed_pid_pivot_phase = phase;
  s_l_path_phase_started_ms = now;

  DistanceProfileController_Init(&s_distance_profile,
                                 SPEED_PID_DISTANCE_TARGET_COUNTS,
                                 SPEED_PID_DISTANCE_SLOWDOWN_COUNTS,
                                 SPEED_PID_DISTANCE_ACCELERATION_MS,
                                 SPEED_PID_DISTANCE_MIN_SPEED_COUNTS,
                                 SPEED_PID_TARGET_COUNTS);
  s_distance_slowdown_started = false;
  g_speed_pid_distance_progress_counts = 0L;
  g_speed_pid_distance_remaining_counts = SPEED_PID_DISTANCE_TARGET_COUNTS;
  g_speed_pid_profile_target_x100 =
      (int32_t)(SPEED_PID_DISTANCE_MIN_SPEED_COUNTS * 100.0f);
  SetLeftRightTargets(SPEED_PID_DISTANCE_MIN_SPEED_COUNTS,
                      SPEED_PID_DISTANCE_MIN_SPEED_COUNTS);

  s_yaw_start_mdeg = g_onboard_imu_test_yaw_mdeg;
  g_speed_pid_angle_target_mdeg = SPEED_PID_ANGLE_TARGET_MDEG;
  g_speed_pid_angle_relative_mdeg = 0L;
  YawAngleController_Init(&s_yaw_angle_controller,
                          SPEED_PID_ANGLE_TARGET_MDEG,
                          SPEED_PID_ANGLE_TOLERANCE_MDEG,
                          SPEED_PID_ANGLE_KP_MDPS_PER_MDEG,
                          SPEED_PID_ANGLE_MAX_RATE_MDPS);
  YawRateController_Init(&s_yaw_rate_controller,
                         0.0f,
                         0.0f,
                         SPEED_PID_YAW_KP_COUNTS_PER_DPS,
                         SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND,
                         SPEED_PID_YAW_INTEGRAL_LIMIT,
                         SPEED_PID_YAW_INTEGRAL_ZONE_DPS,
                         SPEED_PID_YAW_MAX_DIFF_COUNTS,
                         SPEED_PID_YAW_FILTER_ALPHA);
  g_speed_pid_yaw_target_mdps = 0L;
  g_speed_pid_yaw_filtered_mdps = 0L;
  g_speed_pid_yaw_difference_x100 = 0L;
  g_speed_pid_yaw_integral_x100 = 0L;

  s_last_control_ms = now;
  s_stall_window_ms = now;
  for (index = 0U; index < 4U; ++index)
  {
    PidController_Init(&s_pid[index], SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD,
                       -SPEED_PID_INTEGRAL_LIMIT, SPEED_PID_INTEGRAL_LIMIT,
                       -SPEED_PID_CORRECTION_LIMIT, SPEED_PID_CORRECTION_LIMIT);
    s_run_start[index] = g_speed_pid_encoder[index];
    s_previous_raw[index] = g_speed_pid_encoder[index];
    s_forward_counts[index] = 0L;
    g_speed_pid_delta[index] = 0L;
    g_speed_pid_speed_x100[index] = 0L;
    WritePwm(index, LimitPwm(SPEED_PID_FEEDFORWARD_PWM));
  }
}
#endif

#ifdef SPEED_PID_PIVOT_LEFT_VARIANT
enum
{
  SPEED_PID_PIVOT_CCW = 1U,
  SPEED_PID_PIVOT_PAUSE = 2U,
  SPEED_PID_PIVOT_CW = 3U
};
static int8_t s_pivot_count_sign;
static uint32_t s_pivot_phase_started_ms;

static void SetPivotLeftDirections(void)
{
  /* 原地逆时针：左侧M1/M3反转，右侧M2/M4保持前进。 */
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);
}

static void SetPivotRightDirections(void)
{
  /* 原地顺时针：左侧M1/M3前进，右侧M2/M4反转。 */
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
}
#endif

static void UpdateButtons(uint32_t now)
{
  GPIO_PinState sample = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  s_start_pressed_edge = false;
  if (sample != s_start_sampled)
  {
    s_start_sampled = sample;
    s_start_changed_ms = now;
  }
  if ((s_start_stable != s_start_sampled) &&
      ((uint32_t)(now - s_start_changed_ms) >= SPEED_PID_DEBOUNCE_MS))
  {
    s_start_stable = s_start_sampled;
    if (s_start_stable == GPIO_PIN_RESET) { s_start_pressed_edge = true; }
  }
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
  sample = HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin);
  s_red_pressed_edge = false;
  if (sample != s_red_sampled)
  {
    s_red_sampled = sample;
    s_red_changed_ms = now;
  }
  if ((s_red_stable != s_red_sampled) &&
      ((uint32_t)(now - s_red_changed_ms) >= SPEED_PID_DEBOUNCE_MS))
  {
    s_red_stable = s_red_sampled;
    if (s_red_stable == GPIO_PIN_RESET) { s_red_pressed_edge = true; }
  }
#endif
}

static bool SafetyButtonPressed(void)
{
  bool red = HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin) == GPIO_PIN_RESET;
  bool blue = HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin) == GPIO_PIN_RESET;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
  /* Mode75中PB3/PB4是动作选择键，不再复用为急停。
   * PB5是唯一按钮急停，按下后保持故障锁止。 */
  (void)red;
  return blue;
#else
  return red || blue;
#endif
}

#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
static uint32_t CurrentRunTimeoutMs(void)
{
  if (ButtonRouteIsSelected())
  {
    return SPEED_PID_BUTTON_ROUTE_RUN_MS;
  }
  return SPEED_PID_BUTTON_STRAIGHT_RUN_MS;
}
#endif

static void Finish(MotorFourSpeedPidState state, uint32_t elapsed)
{
  unsigned int index;
  StopOutputs();
  g_speed_pid_elapsed_ms = elapsed;
  for (index = 0U; index < 4U; ++index)
  {
    g_speed_pid_delta[index] = g_speed_pid_encoder[index] - s_run_start[index];
  }
  g_speed_pid_state = state;
}

void MotorFourSpeedPid_EmergencyStop(void)
{
  StopOutputs();
  if ((g_speed_pid_state < SPEED_PID_M1_STALL) ||
      (g_speed_pid_state > SPEED_PID_INIT_FAULT))
  {
    g_speed_pid_state = SPEED_PID_ABORTED;
  }
}

void MotorFourSpeedPid_LowVoltageStop(void)
{
  /* 欠压优先级高于普通状态；清PWM、方向、目标和所有控制器积分。 */
  StopOutputs();
  g_speed_pid_state = SPEED_PID_LOW_VOLTAGE;
}

static void Start(uint32_t now)
{
  unsigned int index;
  StopOutputs();
#ifdef SPEED_PID_IDENTIFICATION_VARIANT
  SetForwardDirections();
  g_speed_pid_pivot_phase = SPEED_PID_IDENT_FORWARD_PHASE;
  s_identification_pwm = SPEED_PID_IDENT_FIRST_PWM;
  s_identification_step_started_ms = now;
#else
#ifdef SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT
  SetForwardDirections();
  g_speed_pid_pivot_phase = SPEED_PID_FF_FORWARD_PHASE;
  s_feedforward_level = 0U;
  s_feedforward_step_started_ms = now;
#else
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
  if (ButtonRouteIsSelected())
  {
#ifdef SPEED_PID_BUTTON_REVERSE_LEFT_TEST_VARIANT
    /* Mode76只隔离倒车左转，不经过Mode75的2 m直线和停顿阶段。 */
    SetReverseDirections();
    g_speed_pid_pivot_phase = SPEED_PID_BUTTON_REVERSE_LEFT_TEST;
#else
    /* PB4先进入第一段2 m直线；Start末尾再建立本地距离闭环。 */
    SetForwardDirections();
    g_speed_pid_pivot_phase = SPEED_PID_BUTTON_ROUTE_FORWARD_1;
#endif
  }
  else
  {
    SetForwardDirections();
    g_speed_pid_pivot_phase = SPEED_PID_RDK_ACTIVE_PHASE;
  }
#else
#ifdef SPEED_PID_SINGLE_SIDE_LEFT_VARIANT
  SetSingleSideLeftOnlyDirections();
  g_speed_pid_pivot_phase = SPEED_PID_SINGLE_SIDE_PHASE;
#else
#ifdef SPEED_PID_PIVOT_LEFT_VARIANT
  SetPivotLeftDirections();
  g_speed_pid_pivot_phase = SPEED_PID_PIVOT_CCW;
  s_pivot_count_sign = 1;
  s_pivot_phase_started_ms = now;
#else
#ifdef SPEED_PID_REVERSE_DISTANCE_VARIANT
  SetReverseDirections();
#else
  SetForwardDirections();
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
  g_speed_pid_pivot_phase = SPEED_PID_RDK_ACTIVE_PHASE;
#endif
#ifdef SPEED_PID_FORWARD_REVERSE_VARIANT
  g_speed_pid_pivot_phase = SPEED_PID_SEQUENCE_FORWARD;
  s_sequence_phase_started_ms = now;
#elif defined(SPEED_PID_ARC_RETURN_VARIANT)
  g_speed_pid_pivot_phase = SPEED_PID_ARC_RETURN_FORWARD;
  s_arc_return_phase_started_ms = now;
#elif defined(SPEED_PID_B_EFF_CALIBRATION_VARIANT)
  /* B_eff左右圆弧使用独立mode/phase，便于离线拒绝混合方向样本。 */
  g_speed_pid_pivot_phase = SPEED_PID_B_EFF_PHASE;
#elif defined(SPEED_PID_HIGH_SPEED_STOP_VARIANT)
  /* Mode 48单向高速S形停车，phase=110避免与往返序列混淆。 */
  g_speed_pid_pivot_phase = SPEED_PID_HIGH_SPEED_STOP_PHASE;
#endif
#ifdef SPEED_PID_L_PATH_VARIANT
  g_speed_pid_pivot_phase = SPEED_PID_L_PATH_FORWARD_1;
  s_l_path_phase_started_ms = now;
#endif
#endif
#endif
#endif
#endif
#endif
#endif
  /* 丢弃等待期间人工转轮产生的硬件计数，避免首个速度样本出现假尖峰。 */
  __HAL_TIM_SET_COUNTER(&htim8, 0U);
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  s_m2_counter = 0U;
  s_m4_counter = 0U;
  g_speed_pid_encoder[1] = 0;
  g_speed_pid_encoder[3] = 0;
  s_run_started_ms = now;
  s_last_control_ms = now;
  s_stall_window_ms = now;
#ifdef SPEED_PID_IMU_SIDESLIP_VARIANT
  ImuSideslipObserver_StartRun(&s_sideslip_observer);
  g_speed_pid_suggested_heading_mdeg =
      SPEED_PID_SIDESLIP_BASE_HEADING_MDEG;
#endif
#ifdef SPEED_PID_YAW_RATE_VARIANT
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
  if (g_speed_pid_button_action == SPEED_PID_BUTTON_ACTION_STRAIGHT_4M)
  {
    YawRateController_Init(&s_yaw_rate_controller,
                           0.0f,
                           0.0f,
                           SPEED_PID_BUTTON_STRAIGHT_YAW_KP,
                           SPEED_PID_BUTTON_STRAIGHT_YAW_KI,
                           SPEED_PID_BUTTON_STRAIGHT_YAW_INTEGRAL_LIMIT,
                           SPEED_PID_BUTTON_STRAIGHT_YAW_INTEGRAL_ZONE,
                           SPEED_PID_BUTTON_STRAIGHT_YAW_MAX_DIFF,
                           SPEED_PID_YAW_FILTER_ALPHA);
  }
  else
  {
    YawRateController_Init(&s_yaw_rate_controller,
                           0.0f,
                           0.0f,
                           SPEED_PID_YAW_KP_COUNTS_PER_DPS,
                           SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND,
                           SPEED_PID_YAW_INTEGRAL_LIMIT,
                           SPEED_PID_YAW_INTEGRAL_ZONE_DPS,
                           SPEED_PID_YAW_MAX_DIFF_COUNTS,
                           SPEED_PID_YAW_FILTER_ALPHA);
  }
#else
  YawRateController_Init(&s_yaw_rate_controller,
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
                         0.0f,
                         0.0f,
#else
                         (float)SPEED_PID_YAW_TARGET_MDPS / 1000.0f,
                         SPEED_PID_YAW_FEEDFORWARD_DIFF,
#endif
                         SPEED_PID_YAW_KP_COUNTS_PER_DPS,
                         SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND,
                         SPEED_PID_YAW_INTEGRAL_LIMIT,
                         SPEED_PID_YAW_INTEGRAL_ZONE_DPS,
                         SPEED_PID_YAW_MAX_DIFF_COUNTS,
                         SPEED_PID_YAW_FILTER_ALPHA);
#endif
#ifdef SPEED_PID_YAW_ANGLE_VARIANT
  {
    int32_t angle_target_mdeg = SPEED_PID_ANGLE_TARGET_MDEG;
    int32_t angle_tolerance_mdeg = SPEED_PID_ANGLE_TOLERANCE_MDEG;
    float angle_kp = SPEED_PID_ANGLE_KP_MDPS_PER_MDEG;
    int32_t angle_max_rate_mdps = SPEED_PID_ANGLE_MAX_RATE_MDPS;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
    if ((g_speed_pid_button_action == SPEED_PID_BUTTON_ACTION_STRAIGHT_4M) ||
        (ButtonRouteIsSelected() && !ButtonRouteIsTurning()))
    {
      angle_target_mdeg = 0L;
      angle_tolerance_mdeg =
          SPEED_PID_BUTTON_STRAIGHT_ANGLE_TOLERANCE_MDEG;
      angle_kp = SPEED_PID_BUTTON_STRAIGHT_ANGLE_KP;
      angle_max_rate_mdps =
          SPEED_PID_BUTTON_STRAIGHT_ANGLE_MAX_RATE_MDPS;
    }
    else if (ButtonRouteIsSelected())
    {
      /* 路线从直线段开始；94度补偿只在两个转向阶段临时装载。 */
      angle_target_mdeg = 0L;
      angle_tolerance_mdeg =
          SPEED_PID_BUTTON_STRAIGHT_ANGLE_TOLERANCE_MDEG;
      angle_kp = SPEED_PID_BUTTON_STRAIGHT_ANGLE_KP;
      angle_max_rate_mdps =
          SPEED_PID_BUTTON_STRAIGHT_ANGLE_MAX_RATE_MDPS;
    }
#endif
  YawAngleController_Init(&s_yaw_angle_controller,
                           angle_target_mdeg,
                           angle_tolerance_mdeg,
                           angle_kp,
                           angle_max_rate_mdps);
  s_yaw_start_mdeg = g_onboard_imu_test_yaw_mdeg;
#ifdef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
  /* 离线版以编码器左右累计差作为角度；保留赋值仅兼容共用启动流程。 */
  (void)s_yaw_start_mdeg;
#endif
#ifndef SPEED_PID_HEADING_HOLD_VARIANT
  s_taper_integral_released = false;
#endif
  g_speed_pid_angle_target_mdeg = angle_target_mdeg;
  g_speed_pid_angle_relative_mdeg = 0L;
  }
#endif
#ifdef SPEED_PID_DISTANCE_VARIANT
  DistanceProfileController_Init(&s_distance_profile,
                                 SPEED_PID_DISTANCE_TARGET_COUNTS,
                                 SPEED_PID_DISTANCE_SLOWDOWN_COUNTS,
                                 SPEED_PID_DISTANCE_ACCELERATION_MS,
                                 SPEED_PID_DISTANCE_MIN_SPEED_COUNTS,
                                 SPEED_PID_TARGET_COUNTS);
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
  SCurveVelocityProfile_Init(&s_velocity_profile,
                             &s_velocity_profile_config,
                             SPEED_PID_DISTANCE_MIN_SPEED_COUNTS);
#endif
  s_distance_slowdown_started = false;
  g_speed_pid_distance_target_counts = SPEED_PID_DISTANCE_TARGET_COUNTS;
  g_speed_pid_distance_progress_counts = 0L;
  g_speed_pid_distance_remaining_counts = SPEED_PID_DISTANCE_TARGET_COUNTS;
  g_speed_pid_profile_target_x100 =
      (int32_t)(SPEED_PID_DISTANCE_MIN_SPEED_COUNTS * 100.0f);
  SetLeftRightTargets(SPEED_PID_DISTANCE_MIN_SPEED_COUNTS,
                      SPEED_PID_DISTANCE_MIN_SPEED_COUNTS);
#elif defined(SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT)
  SCurveVelocityProfile_Init(&s_rdk_velocity_profile,
                             &s_rdk_velocity_profile_config,
                             0.0f);
  s_rdk_applied_base_counts = 0.0f;
  s_rdk_applied_yaw_mdps = 0L;
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
  s_rdk_drive_direction = 1;
#endif
  s_rdk_direction_ready_ms = 0U;
  s_rdk_requested_linear_mm_s = 0;
  s_rdk_requested_angular_ddeg_s = 0;
  s_rdk_distance_active = false;
  s_rdk_distance_motion_id = 0U;
  s_rdk_distance_mm = 0U;
  s_rdk_distance_speed_mm_s = 0U;
  ProcessedImuYaw_Init(&s_rdk_processed_yaw);
  g_speed_pid_processed_yaw_mdeg = 0L;
  g_speed_pid_processed_yaw_rate_mdps = 0L;
  g_speed_pid_processed_yaw_bias_mdps = 0L;
  g_speed_pid_processed_yaw_confidence_x1000 = 0U;
  g_speed_pid_processed_yaw_control_enabled = 0U;
  SetLeftRightTargets(0.0f, 0.0f);
#elif defined(SPEED_PID_PIVOT_LEFT_VARIANT)
  SetLeftRightTargets(0.0f, SPEED_PID_YAW_MAX_DIFF_COUNTS);
#elif defined(SPEED_PID_SINGLE_SIDE_LEFT_VARIANT)
  SetLeftRightTargets(0.0f, SPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS);
#elif defined(SPEED_PID_RDK_ACTIVE_VARIANT)
  SCurveVelocityProfile_Init(&s_rdk_velocity_profile,
                             &s_rdk_velocity_profile_config,
                             0.0f);
  s_rdk_applied_base_counts = 0.0f;
  s_rdk_applied_yaw_mdps = 0L;
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
  s_rdk_drive_direction = 1;
#endif
  s_rdk_direction_ready_ms = 0U;
  s_rdk_requested_linear_mm_s = 0;
  s_rdk_requested_angular_ddeg_s = 0;
  s_rdk_distance_active = false;
  s_rdk_distance_motion_id = 0U;
  s_rdk_distance_mm = 0U;
  s_rdk_distance_speed_mm_s = 0U;
  ProcessedImuYaw_Init(&s_rdk_processed_yaw);
  g_speed_pid_processed_yaw_mdeg = 0L;
  g_speed_pid_processed_yaw_rate_mdps = 0L;
  g_speed_pid_processed_yaw_bias_mdps = 0L;
  g_speed_pid_processed_yaw_confidence_x1000 = 0U;
  g_speed_pid_processed_yaw_control_enabled = 0U;
  SetLeftRightTargets(0.0f, 0.0f);
#else
  SetLeftRightTargets(SPEED_PID_TARGET_COUNTS, SPEED_PID_TARGET_COUNTS);
#endif
#ifdef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
  ProcessedImuYaw_Init(&s_offline_processed_yaw);
  g_speed_pid_processed_yaw_mdeg = 0L;
  g_speed_pid_processed_yaw_rate_mdps = 0L;
  g_speed_pid_processed_yaw_bias_mdps = 0L;
  g_speed_pid_processed_yaw_confidence_x1000 = 0U;
  g_speed_pid_processed_yaw_control_enabled = 1U;
#endif
#else
#ifdef SPEED_PID_IDENTIFICATION_VARIANT
  SetLeftRightTargets(1.0f, 1.0f);
#elif defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT)
  SetLeftRightTargets(s_feedforward_targets[0], s_feedforward_targets[0]);
#else
  SetLeftRightTargets(SPEED_PID_LEFT_TARGET_COUNTS,
                      SPEED_PID_RIGHT_TARGET_COUNTS);
#endif
#endif
  g_speed_pid_yaw_filtered_mdps = 0L;
  g_speed_pid_yaw_target_mdps = SPEED_PID_YAW_TARGET_MDPS;
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
  g_speed_pid_yaw_target_mdps = 0L;
#endif
  g_speed_pid_yaw_difference_x100 = 0L;
  g_speed_pid_yaw_integral_x100 = 0L;
  for (index = 0U; index < 4U; ++index)
  {
    PidController_Init(&s_pid[index], SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD,
                       -SPEED_PID_INTEGRAL_LIMIT, SPEED_PID_INTEGRAL_LIMIT,
                       -SPEED_PID_CORRECTION_LIMIT, SPEED_PID_CORRECTION_LIMIT);
    s_run_start[index] = g_speed_pid_encoder[index];
    s_previous_raw[index] = g_speed_pid_encoder[index];
    s_forward_counts[index] = 0;
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
    s_remote_expected_counts[index] = 0.0f;
#endif
    g_speed_pid_delta[index] = 0;
    g_speed_pid_speed_x100[index] = 0;
    g_speed_pid_raw_speed_x100[index] = 0;
#ifdef SPEED_PID_HYBRID_SPEED_VARIANT
    HybridSpeedEstimator_Init(&s_speed_estimator[index],
                              &s_speed_estimator_config);
#endif
#ifdef SPEED_PID_IDENTIFICATION_VARIANT
    WritePwm(index, s_identification_pwm);
#elif defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT)
    WritePwm(index, PwmFeedforwardModel_Calculate(
        (uint8_t)index, PWM_FEEDFORWARD_FORWARD,
        s_feedforward_targets[0], SPEED_PID_MAX_PWM_COUNTS));
#elif defined(SPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT)
    if (s_target_counts[index] > 0.1f)
    {
      WritePwm(index, PwmFeedforwardModel_Calculate(
          (uint8_t)index, PWM_FEEDFORWARD_FORWARD,
          s_target_counts[index], SPEED_PID_MAX_PWM_COUNTS));
    }
    else
    {
      WritePwm(index, 0U);
    }
#else
    if (s_target_counts[index] > 0.1f)
    {
      WritePwm(index, LimitPwm(SPEED_PID_FEEDFORWARD_PWM));
    }
    else
    {
      WritePwm(index, 0U);
    }
#endif
  }
  g_speed_pid_elapsed_ms = 0U;
  g_speed_pid_state = SPEED_PID_RUNNING;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
  if (ButtonRouteIsSelected())
  {
#ifdef SPEED_PID_BUTTON_REVERSE_LEFT_TEST_VARIANT
    BeginButtonRouteTurn(now, true);
#else
    BeginButtonRouteDistance(now, SPEED_PID_BUTTON_ROUTE_FORWARD_1, false);
#endif
  }
#endif
}

static void UpdateHardwareEncoders(void)
{
  uint16_t m2_now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);
  uint16_t m4_now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  g_speed_pid_encoder[1] += (int32_t)(int16_t)(m2_now - s_m2_counter);
  g_speed_pid_encoder[3] += (int32_t)(int16_t)(m4_now - s_m4_counter);
  s_m2_counter = m2_now;
  s_m4_counter = m4_now;
}

#ifdef SPEED_PID_IDENTIFICATION_VARIANT
static bool UpdateIdentificationStep(uint32_t now)
{
  unsigned int index;

  if (g_speed_pid_pivot_phase == SPEED_PID_IDENT_PAUSE_PHASE)
  {
    if ((uint32_t)(now - s_identification_step_started_ms) <
        SPEED_PID_IDENT_PAUSE_MS)
    {
      return true;
    }
    UpdateHardwareEncoders();
    SetReverseDirections();
    g_speed_pid_pivot_phase = SPEED_PID_IDENT_REVERSE_PHASE;
    s_identification_pwm = SPEED_PID_IDENT_FIRST_PWM;
    s_identification_step_started_ms = now;
    s_stall_window_ms = now;
    for (index = 0U; index < 4U; ++index)
    {
      s_previous_raw[index] = g_speed_pid_encoder[index];
      s_forward_counts[index] = 0;
      WritePwm(index, s_identification_pwm);
    }
    return true;
  }

  if ((uint32_t)(now - s_identification_step_started_ms) <
      SPEED_PID_IDENT_STEP_MS)
  {
    return false;
  }

  /* 阶梯或换向边界丢弃不足一个20 ms窗口的残余计数，防止归入下一档。 */
  UpdateHardwareEncoders();
  for (index = 0U; index < 4U; ++index)
  {
    s_previous_raw[index] = g_speed_pid_encoder[index];
  }

  if (s_identification_pwm < SPEED_PID_IDENT_LAST_PWM)
  {
    uint16_t next_pwm = (uint16_t)(s_identification_pwm +
                                   SPEED_PID_IDENT_PWM_STEP);
    if (next_pwm > SPEED_PID_IDENT_LAST_PWM)
    {
      next_pwm = SPEED_PID_IDENT_LAST_PWM;
    }
    s_identification_pwm = next_pwm;
    s_identification_step_started_ms = now;
    s_stall_window_ms = now;
    for (index = 0U; index < 4U; ++index)
    {
      s_forward_counts[index] = 0;
      WritePwm(index, s_identification_pwm);
    }
    return true;
  }

  if (g_speed_pid_pivot_phase == SPEED_PID_IDENT_FORWARD_PHASE)
  {
    StopOutputs();
    g_speed_pid_pivot_phase = SPEED_PID_IDENT_PAUSE_PHASE;
    s_identification_step_started_ms = now;
    return true;
  }

  Finish(SPEED_PID_COMPLETE, g_speed_pid_elapsed_ms);
  return true;
}
#endif

#ifdef SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT
static void ApplyFeedforwardValidationStep(PwmFeedforwardDirection direction)
{
  float target = s_feedforward_targets[s_feedforward_level];
  unsigned int index;

  SetLeftRightTargets(target, target);
  for (index = 0U; index < 4U; ++index)
  {
    s_forward_counts[index] = 0L;
    WritePwm(index, PwmFeedforwardModel_Calculate(
        (uint8_t)index, direction, target, SPEED_PID_MAX_PWM_COUNTS));
  }
}

static bool UpdateFeedforwardValidationStep(uint32_t now)
{
  unsigned int index;

  if (g_speed_pid_pivot_phase == SPEED_PID_FF_PAUSE_PHASE)
  {
    if ((uint32_t)(now - s_feedforward_step_started_ms) <
        SPEED_PID_FF_PAUSE_MS)
    {
      return true;
    }
    UpdateHardwareEncoders();
    SetReverseDirections();
    g_speed_pid_pivot_phase = SPEED_PID_FF_REVERSE_PHASE;
    s_feedforward_level = 0U;
    s_feedforward_step_started_ms = now;
    s_last_control_ms = now;
    s_stall_window_ms = now;
    for (index = 0U; index < 4U; ++index)
    {
      s_previous_raw[index] = g_speed_pid_encoder[index];
#ifdef SPEED_PID_HYBRID_SPEED_VARIANT
      HybridSpeedEstimator_Init(&s_speed_estimator[index],
                                &s_speed_estimator_config);
#endif
    }
    ApplyFeedforwardValidationStep(PWM_FEEDFORWARD_REVERSE);
    return true;
  }

  if ((uint32_t)(now - s_feedforward_step_started_ms) <
      SPEED_PID_FF_LEVEL_MS)
  {
    return false;
  }

  /* 分档边界丢弃不足一个20 ms窗口的残余计数。 */
  UpdateHardwareEncoders();
  for (index = 0U; index < 4U; ++index)
  {
    s_previous_raw[index] = g_speed_pid_encoder[index];
  }

  if ((uint8_t)(s_feedforward_level + 1U) < SPEED_PID_FF_LEVEL_COUNT)
  {
    ++s_feedforward_level;
    s_feedforward_step_started_ms = now;
    s_last_control_ms = now;
    s_stall_window_ms = now;
    if (g_speed_pid_pivot_phase == SPEED_PID_FF_FORWARD_PHASE)
    {
      ApplyFeedforwardValidationStep(PWM_FEEDFORWARD_FORWARD);
    }
    else
    {
      ApplyFeedforwardValidationStep(PWM_FEEDFORWARD_REVERSE);
    }
    return true;
  }

  if (g_speed_pid_pivot_phase == SPEED_PID_FF_FORWARD_PHASE)
  {
    StopOutputs();
    SetLeftRightTargets(0.0f, 0.0f);
    g_speed_pid_pivot_phase = SPEED_PID_FF_PAUSE_PHASE;
    s_feedforward_step_started_ms = now;
    return true;
  }

  Finish(SPEED_PID_COMPLETE, g_speed_pid_elapsed_ms);
  return true;
}
#endif

#ifdef SPEED_PID_FORWARD_REVERSE_VARIANT
static void BeginSequenceReverse(uint32_t now)
{
  unsigned int index;

  UpdateHardwareEncoders();
  StopOutputs();
  SetReverseDirections();
  g_speed_pid_pivot_phase = SPEED_PID_SEQUENCE_REVERSE;
  s_sequence_phase_started_ms = now;

  /* 换向后以当前编码器和当前航向建立全新的控制基准。 */
  DistanceProfileController_Init(&s_distance_profile,
                                 SPEED_PID_DISTANCE_TARGET_COUNTS,
                                 SPEED_PID_DISTANCE_SLOWDOWN_COUNTS,
                                 SPEED_PID_DISTANCE_ACCELERATION_MS,
                                 SPEED_PID_DISTANCE_MIN_SPEED_COUNTS,
                                 SPEED_PID_TARGET_COUNTS);
  s_distance_slowdown_started = false;
  g_speed_pid_distance_progress_counts = 0L;
  g_speed_pid_distance_remaining_counts = SPEED_PID_DISTANCE_TARGET_COUNTS;
  g_speed_pid_profile_target_x100 =
      (int32_t)(SPEED_PID_DISTANCE_MIN_SPEED_COUNTS * 100.0f);
  SetLeftRightTargets(SPEED_PID_DISTANCE_MIN_SPEED_COUNTS,
                      SPEED_PID_DISTANCE_MIN_SPEED_COUNTS);

  s_yaw_start_mdeg = g_onboard_imu_test_yaw_mdeg;
  g_speed_pid_angle_relative_mdeg = 0L;
  YawAngleController_Init(&s_yaw_angle_controller,
                          SPEED_PID_ANGLE_TARGET_MDEG,
                          SPEED_PID_ANGLE_TOLERANCE_MDEG,
                          SPEED_PID_ANGLE_KP_MDPS_PER_MDEG,
                          SPEED_PID_ANGLE_MAX_RATE_MDPS);
  YawRateController_Init(&s_yaw_rate_controller,
                         0.0f,
                         0.0f,
                         SPEED_PID_YAW_KP_COUNTS_PER_DPS,
                         SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND,
                         SPEED_PID_YAW_INTEGRAL_LIMIT,
                         SPEED_PID_YAW_INTEGRAL_ZONE_DPS,
                         SPEED_PID_YAW_MAX_DIFF_COUNTS,
                         SPEED_PID_YAW_FILTER_ALPHA);
  g_speed_pid_yaw_target_mdps = 0L;
  g_speed_pid_yaw_filtered_mdps = 0L;
  g_speed_pid_yaw_difference_x100 = 0L;
  g_speed_pid_yaw_integral_x100 = 0L;

  s_last_control_ms = now;
  s_stall_window_ms = now;
  for (index = 0U; index < 4U; ++index)
  {
    PidController_Init(&s_pid[index], SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD,
                       -SPEED_PID_INTEGRAL_LIMIT, SPEED_PID_INTEGRAL_LIMIT,
                       -SPEED_PID_CORRECTION_LIMIT, SPEED_PID_CORRECTION_LIMIT);
    s_run_start[index] = g_speed_pid_encoder[index];
    s_previous_raw[index] = g_speed_pid_encoder[index];
    s_forward_counts[index] = 0L;
    g_speed_pid_delta[index] = 0L;
    g_speed_pid_speed_x100[index] = 0L;
    WritePwm(index, LimitPwm(SPEED_PID_FEEDFORWARD_PWM));
  }
}
#endif

#ifdef SPEED_PID_PIVOT_LEFT_VARIANT
static void BeginPivotClockwise(uint32_t now)
{
  unsigned int index;
  UpdateHardwareEncoders();
  StopOutputs();
  SetPivotRightDirections();
  s_pivot_count_sign = -1;
  s_pivot_phase_started_ms = now;
  g_speed_pid_pivot_phase = SPEED_PID_PIVOT_CW;
  s_yaw_start_mdeg = g_onboard_imu_test_yaw_mdeg;
  g_speed_pid_angle_relative_mdeg = 0L;
  g_speed_pid_angle_target_mdeg = -SPEED_PID_ANGLE_TARGET_MDEG;
  YawAngleController_Init(&s_yaw_angle_controller,
                          -SPEED_PID_ANGLE_TARGET_MDEG,
                          SPEED_PID_ANGLE_TOLERANCE_MDEG,
                          SPEED_PID_ANGLE_KP_MDPS_PER_MDEG,
                          SPEED_PID_ANGLE_MAX_RATE_MDPS);
  YawRateController_Init(&s_yaw_rate_controller,
                         (float)-SPEED_PID_YAW_TARGET_MDPS / 1000.0f,
                         -SPEED_PID_YAW_FEEDFORWARD_DIFF,
                         SPEED_PID_YAW_KP_COUNTS_PER_DPS,
                         SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND,
                         SPEED_PID_YAW_INTEGRAL_LIMIT,
                         SPEED_PID_YAW_INTEGRAL_ZONE_DPS,
                         SPEED_PID_YAW_MAX_DIFF_COUNTS,
                         SPEED_PID_YAW_FILTER_ALPHA);
#ifndef SPEED_PID_HEADING_HOLD_VARIANT
  s_taper_integral_released = false;
#endif
  SetLeftRightTargets(SPEED_PID_YAW_MAX_DIFF_COUNTS, 0.0f);
  g_speed_pid_yaw_target_mdps = -SPEED_PID_YAW_TARGET_MDPS;
  g_speed_pid_yaw_filtered_mdps = 0L;
  g_speed_pid_yaw_difference_x100 = 0L;
  g_speed_pid_yaw_integral_x100 = 0L;
  s_last_control_ms = now;
  s_stall_window_ms = now;
  for (index = 0U; index < 4U; ++index)
  {
    PidController_Init(&s_pid[index], SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD,
                       -SPEED_PID_INTEGRAL_LIMIT, SPEED_PID_INTEGRAL_LIMIT,
                       -SPEED_PID_CORRECTION_LIMIT, SPEED_PID_CORRECTION_LIMIT);
    s_previous_raw[index] = g_speed_pid_encoder[index];
    s_forward_counts[index] = 0;
    g_speed_pid_speed_x100[index] = 0L;
    if (s_target_counts[index] > 0.1f)
    {
      WritePwm(index, LimitPwm(SPEED_PID_FEEDFORWARD_PWM));
    }
    else
    {
      WritePwm(index, 0U);
    }
  }
}
#endif

static void UpdateControl(uint32_t now)
{
#ifndef SPEED_PID_PIVOT_LEFT_VARIANT
#if defined(SPEED_PID_FORWARD_REVERSE_VARIANT) || \
    defined(SPEED_PID_IDENTIFICATION_VARIANT) || \
    defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT) || \
    defined(SPEED_PID_L_PATH_VARIANT) || \
    defined(SPEED_PID_ARC_RETURN_VARIANT) || \
    defined(SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT) || \
    defined(SPEED_PID_CONTINUOUS_REMOTE_VARIANT)
  static const int8_t forward_travel_sign[4] = {-1, 1, -1, 1};
  static const int8_t reverse_travel_sign[4] = {1, -1, 1, -1};
  const int8_t *travel_sign = forward_travel_sign;
#ifdef SPEED_PID_IDENTIFICATION_VARIANT
  if (g_speed_pid_pivot_phase == SPEED_PID_IDENT_REVERSE_PHASE)
#elif defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT)
  if (g_speed_pid_pivot_phase == SPEED_PID_FF_REVERSE_PHASE)
#elif defined(SPEED_PID_FORWARD_REVERSE_VARIANT)
  if (g_speed_pid_pivot_phase == SPEED_PID_SEQUENCE_REVERSE)
#elif defined(SPEED_PID_ARC_RETURN_VARIANT)
  if (g_speed_pid_pivot_phase == SPEED_PID_ARC_RETURN_REVERSE)
#elif defined(SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT)
  if (ButtonRouteIsReverseMotion())
#elif defined(SPEED_PID_CONTINUOUS_REMOTE_VARIANT)
  if (s_rdk_requested_linear_mm_s < 0)
#else
  if ((g_speed_pid_pivot_phase == SPEED_PID_L_PATH_TURN_RIGHT) ||
      (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_REVERSE_2) ||
      (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_REVERSE_1))
#endif
  {
    travel_sign = reverse_travel_sign;
  }
#elif defined(SPEED_PID_REVERSE_DISTANCE_VARIANT)
  /* 后退时四轮原始编码器符号与前进完全相反。 */
  static const int8_t travel_sign[4] = {1, -1, 1, -1};
#else
  static const int8_t travel_sign[4] = {-1, 1, -1, 1};
#endif
#endif
  uint32_t dt_ms = (uint32_t)(now - s_last_control_ms);
  unsigned int index;
  if (dt_ms < SPEED_PID_SAMPLE_MS) { return; }
  s_last_control_ms = now;
  UpdateHardwareEncoders();

#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
  if (s_rdk_requested_linear_mm_s != 0)
  {
    int8_t requested_direction =
        (s_rdk_requested_linear_mm_s < 0) ? -1 : 1;
    if (requested_direction != s_rdk_drive_direction)
    {
      /* H桥换向前立即断PWM、清PI与S曲线，再设置方向脚并等待机械惯性衰减。
       * UART心跳和运动帧仍继续，故不会把受控换向误判为通信失联。 */
      StopOutputs();
      if (requested_direction < 0)
      {
        SetReverseDirections();
      }
      else
      {
        SetForwardDirections();
      }
      s_rdk_drive_direction = requested_direction;
      s_rdk_direction_ready_ms = now + SPEED_PID_RDK_DIRECTION_PAUSE_MS;
      s_stall_window_ms = now;
      for (index = 0U; index < 4U; ++index)
      {
        s_forward_counts[index] = 0L;
        s_remote_expected_counts[index] = 0.0f;
      }
    }
  }
#endif

#ifdef SPEED_PID_DISTANCE_VARIANT
#ifdef SPEED_PID_L_PATH_VARIANT
  if ((g_speed_pid_pivot_phase != SPEED_PID_L_PATH_TURN_LEFT) &&
      (g_speed_pid_pivot_phase != SPEED_PID_L_PATH_TURN_RIGHT))
#endif
  {
    int32_t progress_sum = 0L;
#ifdef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
    int32_t left_progress_sum = 0L;
    int32_t right_progress_sum = 0L;
#endif
    float profile_target;
    for (index = 0U; index < 4U; ++index)
    {
      int32_t raw_progress = g_speed_pid_encoder[index] - s_run_start[index];
      int32_t normalized_progress = raw_progress * travel_sign[index];
      progress_sum += normalized_progress;
#ifdef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
      if ((index == 0U) || (index == 2U))
      {
        left_progress_sum += normalized_progress;
      }
      else
      {
        right_progress_sum += normalized_progress;
      }
#endif
    }
#ifdef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
    g_speed_pid_angle_target_mdeg = 0L;
    g_speed_pid_angle_relative_mdeg =
        ((right_progress_sum - left_progress_sum) / 2L) *
        SPEED_PID_OFFLINE_ENCODER_YAW_MDEG_PER_COUNT;
#endif
    g_speed_pid_distance_progress_counts = progress_sum / 4L;
    g_speed_pid_distance_remaining_counts =
        SPEED_PID_DISTANCE_TARGET_COUNTS -
        g_speed_pid_distance_progress_counts;
    if (g_speed_pid_distance_remaining_counts < 0L)
    {
      g_speed_pid_distance_remaining_counts = 0L;
    }
    if (!s_distance_slowdown_started &&
        (g_speed_pid_distance_remaining_counts <=
         SPEED_PID_DISTANCE_SLOWDOWN_COUNTS))
    {
      for (index = 0U; index < 4U; ++index)
      {
        PidController_Reset(&s_pid[index]);
      }
      s_distance_slowdown_started = true;
    }
    profile_target = DistanceProfileController_Update(
        &s_distance_profile,
        g_speed_pid_distance_progress_counts,
#ifdef SPEED_PID_FORWARD_REVERSE_VARIANT
        (uint32_t)(now - s_sequence_phase_started_ms));
#elif defined(SPEED_PID_L_PATH_VARIANT)
        (uint32_t)(now - s_l_path_phase_started_ms));
#else
        (uint32_t)(now - s_run_started_ms));
#endif
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
    profile_target = SCurveVelocityProfile_Update(
        &s_velocity_profile, profile_target, dt_ms);
    if (profile_target < SPEED_PID_DISTANCE_MIN_SPEED_COUNTS)
    {
      profile_target = SPEED_PID_DISTANCE_MIN_SPEED_COUNTS;
    }
#endif
    g_speed_pid_profile_target_x100 = (int32_t)(profile_target * 100.0f);
    SetLeftRightTargets(profile_target, profile_target);
  }
#endif

#ifdef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
  ProcessedImuYaw_Update(
      &s_offline_processed_yaw,
      g_onboard_imu_test_yaw_rate_mdps,
      dt_ms,
      g_onboard_imu_test_sample.valid &&
          (g_onboard_imu_test_state == ONBOARD_IMU_TEST_READY),
      OfflineProcessedYawAdaptationAllowed());
  g_speed_pid_processed_yaw_mdeg =
      ProcessedImuYaw_GetRelativeYawMdeg(&s_offline_processed_yaw);
  g_speed_pid_processed_yaw_rate_mdps =
      ProcessedImuYaw_GetCorrectedRateMdps(&s_offline_processed_yaw);
  g_speed_pid_processed_yaw_bias_mdps =
      ProcessedImuYaw_GetBiasMdps(&s_offline_processed_yaw);
  g_speed_pid_processed_yaw_confidence_x1000 =
      ProcessedImuYaw_GetConfidenceX1000(&s_offline_processed_yaw);
  g_speed_pid_processed_yaw_control_enabled = 1U;
#endif

#ifdef SPEED_PID_YAW_RATE_VARIANT
  {
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
    float requested_base_counts;
    int32_t requested_yaw_mdps =
        (int32_t)s_rdk_requested_angular_ddeg_s * 100L;
    int32_t yaw_step = requested_yaw_mdps - s_rdk_applied_yaw_mdps;

    ProcessedImuYaw_Update(
        &s_rdk_processed_yaw,
        g_onboard_imu_test_yaw_rate_mdps,
        dt_ms,
        g_onboard_imu_test_sample.valid &&
            (g_onboard_imu_test_state == ONBOARD_IMU_TEST_READY),
        RdkProcessedYawAdaptationAllowed());
    g_speed_pid_processed_yaw_mdeg =
        ProcessedImuYaw_GetRelativeYawMdeg(&s_rdk_processed_yaw);
    g_speed_pid_processed_yaw_rate_mdps =
        ProcessedImuYaw_GetCorrectedRateMdps(&s_rdk_processed_yaw);
    g_speed_pid_processed_yaw_bias_mdps =
        ProcessedImuYaw_GetBiasMdps(&s_rdk_processed_yaw);
    g_speed_pid_processed_yaw_confidence_x1000 =
        ProcessedImuYaw_GetConfidenceX1000(&s_rdk_processed_yaw);

    if (s_rdk_distance_active)
    {
      static const int8_t rdk_forward_sign[4] = {-1, 1, -1, 1};
      static const int8_t rdk_reverse_sign[4] = {1, -1, 1, -1};
      const int8_t *rdk_travel_sign = rdk_forward_sign;
      int32_t wheel_progress[4];
      int32_t progress_sum = 0L;
      int32_t left_progress;
      int32_t right_progress;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
      if (ButtonRouteIsReverseMotion())
      {
        rdk_travel_sign = rdk_reverse_sign;
      }
#else
      (void)rdk_reverse_sign;
#endif
      for (index = 0U; index < 4U; ++index)
      {
        int32_t raw_progress =
            g_speed_pid_encoder[index] - s_rdk_distance_start[index];
        wheel_progress[index] = raw_progress * rdk_travel_sign[index];
        progress_sum += wheel_progress[index];
      }
      left_progress = (wheel_progress[0] + wheel_progress[2]) / 2L;
      right_progress = (wheel_progress[1] + wheel_progress[3]) / 2L;
      /* 正arel表示车体向左转。左轮累计更多意味着物理向右转，
       * 因此这里使用right-left，避免再次相信振动下错误的IMU低频方向。 */
      g_speed_pid_angle_target_mdeg = 0L;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
      if (ButtonRouteIsReverseMotion())
      {
        /* 倒车时较大的右轮行程会使车体向右，物理航向符号与前进相反。 */
        g_speed_pid_angle_relative_mdeg =
            (left_progress - right_progress) *
            SPEED_PID_RDK_ENCODER_YAW_MDEG_PER_COUNT;
      }
      else
#endif
      {
        g_speed_pid_angle_relative_mdeg =
            (right_progress - left_progress) *
            SPEED_PID_RDK_ENCODER_YAW_MDEG_PER_COUNT;
      }
      g_speed_pid_distance_progress_counts = progress_sum / 4L;
      if (g_speed_pid_distance_progress_counts < 0L)
      {
        g_speed_pid_distance_progress_counts = 0L;
      }
      g_speed_pid_distance_remaining_counts =
          g_speed_pid_distance_target_counts -
          g_speed_pid_distance_progress_counts;
      if (g_speed_pid_distance_remaining_counts < 0L)
      {
        g_speed_pid_distance_remaining_counts = 0L;
      }
      requested_base_counts = DistanceProfileController_Update(
          &s_rdk_distance_profile,
          g_speed_pid_distance_progress_counts,
          (uint32_t)(now - s_rdk_distance_started_ms));
      g_speed_pid_profile_target_x100 =
          (int32_t)(requested_base_counts * 100.0f);
      if (g_speed_pid_angle_relative_mdeg >
          SPEED_PID_RDK_HEADING_TOLERANCE_MDEG)
      {
        requested_yaw_mdps =
            -SPEED_PID_RDK_HEADING_KP_MDPS_PER_MDEG *
            g_speed_pid_angle_relative_mdeg;
      }
      else if (g_speed_pid_angle_relative_mdeg <
               -SPEED_PID_RDK_HEADING_TOLERANCE_MDEG)
      {
        requested_yaw_mdps =
            -SPEED_PID_RDK_HEADING_KP_MDPS_PER_MDEG *
            g_speed_pid_angle_relative_mdeg;
      }
      else
      {
        requested_yaw_mdps = 0L;
      }
      if (requested_yaw_mdps > SPEED_PID_RDK_HEADING_MAX_RATE_MDPS)
      {
        requested_yaw_mdps = SPEED_PID_RDK_HEADING_MAX_RATE_MDPS;
      }
      if (requested_yaw_mdps < -SPEED_PID_RDK_HEADING_MAX_RATE_MDPS)
      {
        requested_yaw_mdps = -SPEED_PID_RDK_HEADING_MAX_RATE_MDPS;
      }
      yaw_step = requested_yaw_mdps - s_rdk_applied_yaw_mdps;
    }
    else
    {
      int32_t requested_linear_magnitude = s_rdk_requested_linear_mm_s;
      if (requested_linear_magnitude < 0)
      {
        requested_linear_magnitude = -requested_linear_magnitude;
      }
      requested_base_counts =
          (float)requested_linear_magnitude * SPEED_PID_RDK_COUNTS_PER_MM *
          ((float)SPEED_PID_SAMPLE_MS / 1000.0f);
      if ((int32_t)(now - s_rdk_direction_ready_ms) < 0)
      {
        requested_base_counts = 0.0f;
        requested_yaw_mdps = 0L;
        yaw_step = requested_yaw_mdps - s_rdk_applied_yaw_mdps;
      }
      g_speed_pid_distance_target_counts = 0L;
      g_speed_pid_distance_progress_counts = 0L;
      g_speed_pid_distance_remaining_counts = 0L;
      g_speed_pid_profile_target_x100 =
          (int32_t)(requested_base_counts * 100.0f);
    }
    /* Mode72专用辨识包络内的0..300 mm/s命令变化使用
     * 限加速度、限加加速度的S曲线。这里使用实际控制周期dt_ms，
     * 避免主循环偶发延迟改变物理斜率；安全故障仍立即切零。 */
    s_rdk_applied_base_counts = SCurveVelocityProfile_Update(
        &s_rdk_velocity_profile, requested_base_counts, dt_ms);
    if (s_rdk_applied_base_counts < 0.0f)
    {
      s_rdk_applied_base_counts = 0.0f;
      SCurveVelocityProfile_Stop(&s_rdk_velocity_profile);
    }
    if (yaw_step > SPEED_PID_RDK_YAW_SLEW_MDPS_PER_SAMPLE)
    {
      yaw_step = SPEED_PID_RDK_YAW_SLEW_MDPS_PER_SAMPLE;
    }
    if (yaw_step < -SPEED_PID_RDK_YAW_SLEW_MDPS_PER_SAMPLE)
    {
      yaw_step = -SPEED_PID_RDK_YAW_SLEW_MDPS_PER_SAMPLE;
    }
    s_rdk_applied_yaw_mdps += yaw_step;
    YawRateController_SetTarget(
        &s_yaw_rate_controller,
        (float)s_rdk_applied_yaw_mdps / 1000.0f,
        ((float)s_rdk_applied_yaw_mdps / 1000.0f) *
            SPEED_PID_YAW_FEEDFORWARD_PER_DPS);
    g_speed_pid_yaw_target_mdps = s_rdk_applied_yaw_mdps;
#endif
#ifdef SPEED_PID_YAW_ANGLE_VARIANT
    int32_t target_rate_mdps;
    int32_t target_rate_magnitude_mdps;
    float feedforward_difference;
#ifdef SPEED_PID_IMU_SIDESLIP_VARIANT
    float measured_forward_counts;
    int32_t suggested_heading_mdeg;
    bool adaptation_allowed;
    measured_forward_counts =
        ((float)g_speed_pid_speed_x100[0] +
         (float)g_speed_pid_speed_x100[1] +
         (float)g_speed_pid_speed_x100[2] +
         (float)g_speed_pid_speed_x100[3]) / 400.0f;
    adaptation_allowed =
        (g_speed_pid_elapsed_ms >= SPEED_PID_SIDESLIP_ENABLE_DELAY_MS);
#ifdef SPEED_PID_DISTANCE_VARIANT
    if (s_distance_slowdown_started)
    {
      adaptation_allowed = false;
    }
#endif
    g_speed_pid_lateral_accel_mg =
        g_onboard_imu_test_sample.accel_cal_x_mg;
    suggested_heading_mdeg = ImuSideslipObserver_Update(
        &s_sideslip_observer,
        g_speed_pid_lateral_accel_mg,
        g_onboard_imu_test_sample.accel_cal_z_mg,
        g_onboard_imu_test_roll_rate_mdps,
        g_onboard_imu_test_yaw_rate_mdps,
        measured_forward_counts,
        dt_ms,
        g_onboard_imu_test_sample.valid,
        adaptation_allowed);
#ifdef SPEED_PID_SIDESLIP_DISTANCE_FLOOR_VARIANT
    {
      int32_t floor_heading_mdeg;
      floor_heading_mdeg = CalculateDistanceHeadingSchedule();

      if (suggested_heading_mdeg < floor_heading_mdeg)
      {
        suggested_heading_mdeg = floor_heading_mdeg;
        s_sideslip_observer.suggested_heading_mdeg = floor_heading_mdeg;
        s_sideslip_observer.suggested_heading_float_mdeg =
            (float)floor_heading_mdeg;
      }
    }
#endif
    g_speed_pid_lateral_bias_mg =
        (int32_t)s_sideslip_observer.lateral_bias_mg;
    g_speed_pid_lateral_residual_mg =
        (int32_t)s_sideslip_observer.filtered_residual_mg;
    g_speed_pid_roll_gravity_lateral_mg =
        (int32_t)s_sideslip_observer.roll_gravity_lateral_mg;
    g_speed_pid_lateral_velocity_mm_s =
        (int32_t)s_sideslip_observer.lateral_velocity_mm_s;
    g_speed_pid_sideslip_angle_mdeg =
        s_sideslip_observer.sideslip_angle_mdeg;
    g_speed_pid_suggested_heading_mdeg = suggested_heading_mdeg;
    g_speed_pid_sideslip_observation_active =
        s_sideslip_observer.observation_active ? 1U : 0U;
    g_speed_pid_sideslip_direction =
        s_sideslip_observer.slip_direction;
    g_speed_pid_sideslip_consistent_ms =
        s_sideslip_observer.consistent_slip_ms;
#ifdef SPEED_PID_IMU_LATERAL_UNTRUSTED_VARIANT
    /* 六轴IMU在无外部横向参考时不能长期区分侧滑、横滚重力投影和
     * 零偏。保留原始影子量用于日志，但明确撤销有效/方向/置信度。 */
    g_speed_pid_sideslip_observation_active = 0U;
#endif
#ifdef SPEED_PID_DISTANCE_HEADING_SCHEDULE_VARIANT
    {
      int32_t scheduled_heading_mdeg;
      scheduled_heading_mdeg = CalculateDistanceHeadingSchedule();
      YawAngleController_SetTarget(&s_yaw_angle_controller,
                                   scheduled_heading_mdeg);
      g_speed_pid_angle_target_mdeg = scheduled_heading_mdeg;
    }
#elif defined(SPEED_PID_IMU_SIDESLIP_ACTIVE_VARIANT)
    YawAngleController_SetTarget(&s_yaw_angle_controller,
                                 suggested_heading_mdeg);
    g_speed_pid_angle_target_mdeg = suggested_heading_mdeg;
#endif
#endif
#ifndef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
    if (!s_rdk_distance_active)
    {
      g_speed_pid_angle_relative_mdeg =
          g_onboard_imu_test_yaw_mdeg - s_yaw_start_mdeg;
    }
#else
    g_speed_pid_angle_relative_mdeg =
        g_onboard_imu_test_yaw_mdeg - s_yaw_start_mdeg;
#endif
#endif
    target_rate_mdps = YawAngleController_Update(
        &s_yaw_angle_controller, g_speed_pid_angle_relative_mdeg);
    target_rate_magnitude_mdps = target_rate_mdps;
    if (target_rate_magnitude_mdps < 0L)
    {
      target_rate_magnitude_mdps = -target_rate_magnitude_mdps;
    }
    /* 只在首次进入角度减速段时清一次轮速积分。
     * 不用瞬时差速下降作为条件，避免角速度噪声造成反复清积分。 */
#ifndef SPEED_PID_HEADING_HOLD_VARIANT
    if ((target_rate_magnitude_mdps < SPEED_PID_ANGLE_MAX_RATE_MDPS) &&
        !s_taper_integral_released)
    {
      for (index = 0U; index < 4U; ++index)
      {
        PidController_Reset(&s_pid[index]);
      }
      s_taper_integral_released = true;
    }
#else
    (void)target_rate_magnitude_mdps;
#endif
#ifdef SPEED_PID_L_PATH_VARIANT
    if ((g_speed_pid_pivot_phase == SPEED_PID_L_PATH_TURN_LEFT) ||
        (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_TURN_RIGHT))
    {
      feedforward_difference = ((float)target_rate_mdps / 1000.0f) *
          SPEED_PID_L_TURN_FEEDFORWARD_PER_DPS;
    }
    else
    {
      feedforward_difference = ((float)target_rate_mdps / 1000.0f) *
          SPEED_PID_YAW_FEEDFORWARD_PER_DPS;
    }
#else
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
    if ((g_speed_pid_button_action == SPEED_PID_BUTTON_ACTION_STRAIGHT_4M) ||
        (ButtonRouteIsSelected() && !ButtonRouteIsTurning()))
    {
      feedforward_difference = ((float)target_rate_mdps / 1000.0f) *
          SPEED_PID_BUTTON_STRAIGHT_YAW_FF_PER_DPS;
    }
    else
    {
      feedforward_difference = ((float)target_rate_mdps / 1000.0f) *
          SPEED_PID_YAW_FEEDFORWARD_PER_DPS;
    }
#else
    feedforward_difference = ((float)target_rate_mdps / 1000.0f) *
        SPEED_PID_YAW_FEEDFORWARD_PER_DPS;
#endif
#endif
    YawRateController_SetTarget(&s_yaw_rate_controller,
                                (float)target_rate_mdps / 1000.0f,
                                feedforward_difference);
    g_speed_pid_yaw_target_mdps = target_rate_mdps;
#endif
#if defined(SPEED_PID_RDK_ACTIVE_VARIANT) || \
    defined(SPEED_PID_ENCODER_HEADING_HOLD_VARIANT)
    int32_t yaw_rate_feedback_mdps = g_onboard_imu_test_yaw_rate_mdps;
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
    if (s_rdk_distance_active)
    {
      yaw_rate_feedback_mdps = g_speed_pid_processed_yaw_rate_mdps;
    }
#endif
#ifdef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
    yaw_rate_feedback_mdps = g_speed_pid_processed_yaw_rate_mdps;
#endif
    float difference = YawRateController_Update(
        &s_yaw_rate_controller, yaw_rate_feedback_mdps,
        (float)dt_ms / 1000.0f);
#else
    float difference = YawRateController_Update(
        &s_yaw_rate_controller, g_onboard_imu_test_yaw_rate_mdps,
        (float)dt_ms / 1000.0f);
#endif
#ifdef SPEED_PID_PIVOT_LEFT_VARIANT
    float pivot_outer_target = difference;
    float pivot_inner_target;
    float left_target;
    float right_target;
    if (pivot_outer_target < 0.0f)
    {
      pivot_outer_target = -pivot_outer_target;
    }
    pivot_inner_target = pivot_outer_target * SPEED_PID_PIVOT_INNER_RATIO;
    if (g_speed_pid_pivot_phase == SPEED_PID_PIVOT_CW)
    {
      left_target = pivot_outer_target;
      right_target = pivot_inner_target;
    }
    else
    {
      left_target = pivot_inner_target;
      right_target = pivot_outer_target;
    }
#else
#ifdef SPEED_PID_L_PATH_VARIANT
    float left_target;
    float right_target;
    if ((g_speed_pid_pivot_phase == SPEED_PID_L_PATH_TURN_LEFT) ||
        (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_TURN_RIGHT))
    {
      float outer_target = difference;
      if (outer_target < 0.0f)
      {
        outer_target = -outer_target;
      }
      if (outer_target > SPEED_PID_L_TURN_MAX_SPEED_COUNTS)
      {
        outer_target = SPEED_PID_L_TURN_MAX_SPEED_COUNTS;
      }
      /* 两次转向使用相同的左侧支点。第一次右轮向前，
       * 第二次右轮反转，目标幅值相同才能沿同一圆弧退回。 */
      left_target = 0.0f;
      right_target = outer_target;
    }
    else
    {
      float base_target =
          (float)g_speed_pid_profile_target_x100 / 100.0f;
      float maximum_heading_difference = base_target - 5.0f;
      if (maximum_heading_difference < 0.0f)
      {
        maximum_heading_difference = 0.0f;
      }
      if (difference > maximum_heading_difference)
      {
        difference = maximum_heading_difference;
      }
      if (difference < -maximum_heading_difference)
      {
        difference = -maximum_heading_difference;
      }
      if ((g_speed_pid_pivot_phase == SPEED_PID_L_PATH_REVERSE_2) ||
          (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_REVERSE_1))
      {
        left_target = base_target + difference;
        right_target = base_target - difference;
      }
      else
      {
        left_target = base_target - difference;
        right_target = base_target + difference;
      }
    }
#else
#ifdef SPEED_PID_DISTANCE_VARIANT
    float base_target = (float)g_speed_pid_profile_target_x100 / 100.0f;
#ifdef SPEED_PID_TERMINAL_HEADING_TAPER_VARIANT
    float minimum_wheel_target = SPEED_PID_DISTANCE_MIN_SPEED_COUNTS;
    float heading_authority = 1.0f;
    float heading_authority_range =
        SPEED_PID_TERMINAL_HEADING_FULL_SPEED_COUNTS - minimum_wheel_target;
    float maximum_heading_difference;
    if ((base_target < SPEED_PID_TERMINAL_HEADING_FULL_SPEED_COUNTS) &&
        (heading_authority_range > 0.0f))
    {
      heading_authority =
          (base_target - minimum_wheel_target) / heading_authority_range;
      if (heading_authority < 0.0f) { heading_authority = 0.0f; }
      if (heading_authority > 1.0f) { heading_authority = 1.0f; }
    }
    difference *= heading_authority;
    /* 已确认当前地面6 counts/20 ms才是可靠下限。
     * 减速末段不能再沿用旧的硬编码5，否则一侧会进入机械死区。 */
    maximum_heading_difference = base_target - minimum_wheel_target;
#else
    float maximum_heading_difference = base_target - 5.0f;
#endif
    if (maximum_heading_difference < 0.0f)
    {
      maximum_heading_difference = 0.0f;
    }
    if (difference > maximum_heading_difference)
    {
      difference = maximum_heading_difference;
    }
    if (difference < -maximum_heading_difference)
    {
      difference = -maximum_heading_difference;
    }
#else
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
    float base_target = s_rdk_applied_base_counts;
    if (ButtonRouteIsTurning())
    {
      if (difference < 0.0f)
      {
        difference = -difference;
      }
      if (difference > SPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS)
      {
        difference = SPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS;
      }
    }
    else
    {
      float maximum_heading_difference = base_target;
      if (difference > maximum_heading_difference)
      {
        difference = maximum_heading_difference;
      }
      if (difference < -maximum_heading_difference)
      {
        difference = -maximum_heading_difference;
      }
    }
#else
#ifdef SPEED_PID_SINGLE_SIDE_LEFT_VARIANT
    if (difference < 0.0f)
    {
      difference = -difference;
    }
    if (difference > SPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS)
    {
      difference = SPEED_PID_SINGLE_SIDE_MAX_SPEED_COUNTS;
    }
#else
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
    float base_target = s_rdk_applied_base_counts;
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
    float maximum_heading_difference =
        base_target - SPEED_PID_RDK_DISTANCE_MIN_SPEED_COUNTS;
    if (maximum_heading_difference < 0.0f)
    {
      maximum_heading_difference = 0.0f;
    }
    /* 普通停车阶段只做左右等速S曲线减速。此前偏航环的残余输出会把
     * 一侧压到0、另一侧抬高，既造成停车划弧又可能误触发单轮堵转。 */
    if (!s_rdk_distance_active &&
        (s_rdk_requested_linear_mm_s == 0) &&
        (s_rdk_requested_angular_ddeg_s == 0))
    {
      difference = 0.0f;
    }
#else
    float maximum_heading_difference = base_target;
#endif
    if (difference > maximum_heading_difference)
    {
      difference = maximum_heading_difference;
    }
    if (difference < -maximum_heading_difference)
    {
      difference = -maximum_heading_difference;
    }
#else
    float base_target = SPEED_PID_TARGET_COUNTS;
#endif
#endif
#endif
#endif
#if defined(SPEED_PID_FORWARD_REVERSE_VARIANT) || \
    defined(SPEED_PID_ARC_RETURN_VARIANT)
    float left_target;
    float right_target;
#ifdef SPEED_PID_FORWARD_REVERSE_VARIANT
    if (g_speed_pid_pivot_phase == SPEED_PID_SEQUENCE_REVERSE)
#else
    if (g_speed_pid_pivot_phase == SPEED_PID_ARC_RETURN_REVERSE)
#endif
    {
      left_target = base_target + difference;
      right_target = base_target - difference;
    }
    else
    {
      left_target = base_target - difference;
      right_target = base_target + difference;
    }
#elif defined(SPEED_PID_REVERSE_DISTANCE_VARIANT)
    /* 后退时速度方向为负，相同车体角速度需要与前进相反的幅值差速。 */
    float left_target = base_target + difference;
    float right_target = base_target - difference;
#elif defined(SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT)
    float left_target;
    float right_target;
    if (ButtonRouteIsTurning())
    {
      left_target = SPEED_PID_BUTTON_TURN_INNER_SPEED_COUNTS;
      right_target = difference;
      /* 角度外环接近目标时会把目标角速度降得很低。旧逻辑直接把角速度
       * 控制器输出当成右轮速度，导致右轮低于固定6档的左轮，物理差速
       * 反向而IMU仍可能因惯性/振动继续积分。完成判定前必须保持左转。 */
      if (right_target < SPEED_PID_BUTTON_TURN_OUTER_MIN_SPEED_COUNTS)
      {
        right_target = SPEED_PID_BUTTON_TURN_OUTER_MIN_SPEED_COUNTS;
      }
    }
    else if (ButtonRouteIsReverseMotion())
    {
      /* 倒车时相同车体角速度需要与前进相反的轮速幅值差。 */
      left_target = base_target + difference;
      right_target = base_target - difference;
    }
    else
    {
      left_target = base_target - difference;
      right_target = base_target + difference;
    }
#elif defined(SPEED_PID_SINGLE_SIDE_LEFT_VARIANT)
    float left_target = 0.0f;
    float right_target = difference;
#else
    float left_target;
    float right_target;
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
    if (s_rdk_drive_direction < 0)
    {
      /* 倒车时相同车体角速度的左右轮幅值关系与前进相反。 */
      left_target = base_target + difference;
      right_target = base_target - difference;
    }
    else
#endif
    {
      left_target = base_target - difference;
      right_target = base_target + difference;
    }
#endif
#endif
#endif
    SetLeftRightTargets(left_target, right_target);
    g_speed_pid_yaw_filtered_mdps = (int32_t)(
        s_yaw_rate_controller.filtered_rate_dps * 1000.0f);
    g_speed_pid_yaw_difference_x100 = (int32_t)(difference * 100.0f);
    g_speed_pid_yaw_integral_x100 = (int32_t)(
        s_yaw_rate_controller.integral_dps_second * 100.0f);
  }
#endif

  for (index = 0U; index < 4U; ++index)
  {
    int32_t raw_delta = g_speed_pid_encoder[index] - s_previous_raw[index];
#ifdef SPEED_PID_PIVOT_LEFT_VARIANT
    int32_t forward_delta = raw_delta * s_pivot_count_sign;
#else
    int32_t forward_delta = raw_delta * travel_sign[index];
#endif
    float raw_speed = (float)forward_delta * (float)SPEED_PID_SAMPLE_MS /
                      (float)dt_ms;
    float speed = raw_speed;
#ifdef SPEED_PID_HYBRID_SPEED_VARIANT
    speed = HybridSpeedEstimator_Update(&s_speed_estimator[index],
                                        forward_delta, dt_ms);
#endif
#if !defined(SPEED_PID_IDENTIFICATION_VARIANT) && \
    (!defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT) || \
     defined(SPEED_PID_FEEDFORWARD_PI_VARIANT))
    float correction;
#endif
#if defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT) || \
    defined(SPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT)
    uint16_t feedforward_pwm;
#endif
    s_previous_raw[index] = g_speed_pid_encoder[index];
    g_speed_pid_raw_speed_x100[index] = (int32_t)(raw_speed * 100.0f);
    g_speed_pid_speed_x100[index] = (int32_t)(speed * 100.0f);
    g_speed_pid_delta[index] = g_speed_pid_encoder[index] - s_run_start[index];
    if (forward_delta > 0) { s_forward_counts[index] += forward_delta; }
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
    /* s_target_counts是每个标称20 ms周期的目标计数。使用本周期真实dt
     * 积分，避免换向停顿和S曲线刚起步时按窗口末尾目标倒推整段进展。 */
    if (s_target_counts[index] > 0.1f)
    {
      s_remote_expected_counts[index] += s_target_counts[index] *
          (float)dt_ms / (float)SPEED_PID_SAMPLE_MS;
    }
#endif
    if (s_target_counts[index] <= 0.1f)
    {
      PidController_Reset(&s_pid[index]);
      WritePwm(index, 0U);
      continue;
    }
#ifdef SPEED_PID_IDENTIFICATION_VARIANT
    WritePwm(index, s_identification_pwm);
#elif defined(SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT) || \
      defined(SPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT)
#ifdef SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT
    if (g_speed_pid_pivot_phase == SPEED_PID_FF_FORWARD_PHASE)
#elif defined(SPEED_PID_FORWARD_REVERSE_VARIANT)
    if (g_speed_pid_pivot_phase == SPEED_PID_SEQUENCE_FORWARD)
#elif defined(SPEED_PID_ARC_RETURN_VARIANT)
    if (g_speed_pid_pivot_phase == SPEED_PID_ARC_RETURN_FORWARD)
#elif defined(SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT)
    if (!ButtonRouteIsReverseMotion())
#elif defined(SPEED_PID_CONTINUOUS_REMOTE_VARIANT)
    if (s_rdk_drive_direction >= 0)
#else
    /* 普通前进圆弧标定没有换向阶段，始终使用前进方向前馈。 */
    if (true)
#endif
    {
      feedforward_pwm = PwmFeedforwardModel_Calculate(
          (uint8_t)index, PWM_FEEDFORWARD_FORWARD,
          s_target_counts[index], SPEED_PID_MAX_PWM_COUNTS);
    }
    else
    {
      feedforward_pwm = PwmFeedforwardModel_Calculate(
          (uint8_t)index, PWM_FEEDFORWARD_REVERSE,
          s_target_counts[index], SPEED_PID_MAX_PWM_COUNTS);
    }
#if defined(SPEED_PID_FEEDFORWARD_PI_VARIANT) || \
    defined(SPEED_PID_PER_WHEEL_FEEDFORWARD_VARIANT)
    correction = PidController_Update(&s_pid[index], s_target_counts[index],
                                      speed, (float)dt_ms / 1000.0f);
    WritePwm(index, LimitPwm((float)feedforward_pwm + correction));
#else
    WritePwm(index, feedforward_pwm);
#endif
#else
    correction = PidController_Update(&s_pid[index], s_target_counts[index],
                                      speed, (float)dt_ms / 1000.0f);
    WritePwm(index, LimitPwm(SPEED_PID_FEEDFORWARD_PWM + correction));
#endif
  }
}

bool MotorFourSpeedPid_Init(void)
{
  uint32_t now = HAL_GetTick();
  unsigned int index;
  g_speed_pid_state = SPEED_PID_WAITING_IMU;
  g_speed_pid_elapsed_ms = 0U;
  SetLeftRightTargets(SPEED_PID_LEFT_TARGET_COUNTS,
                      SPEED_PID_RIGHT_TARGET_COUNTS);
  g_speed_pid_yaw_filtered_mdps = 0L;
  g_speed_pid_yaw_target_mdps = SPEED_PID_YAW_TARGET_MDPS;
  g_speed_pid_yaw_difference_x100 = 0L;
  g_speed_pid_yaw_integral_x100 = 0L;
  g_speed_pid_angle_target_mdeg = SPEED_PID_ANGLE_TARGET_MDEG;
  g_speed_pid_angle_relative_mdeg = 0L;
  g_speed_pid_pivot_phase = 0U;
  g_speed_pid_distance_target_counts = 0L;
  g_speed_pid_distance_progress_counts = 0L;
  g_speed_pid_distance_remaining_counts = 0L;
  g_speed_pid_profile_target_x100 = 0L;
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
  s_rdk_link_ready = false;
#ifdef SPEED_PID_REMOTE_AUTO_ARM_VARIANT
  s_remote_auto_arm_ready_ms = now;
#endif
  s_rdk_requested_linear_mm_s = 0;
  s_rdk_requested_angular_ddeg_s = 0;
  s_rdk_applied_base_counts = 0.0f;
  s_rdk_applied_yaw_mdps = 0L;
  s_rdk_distance_active = false;
  s_rdk_distance_motion_id = 0U;
  s_rdk_distance_mm = 0U;
  s_rdk_distance_speed_mm_s = 0U;
  s_rdk_distance_started_ms = 0U;
  ProcessedImuYaw_Init(&s_rdk_processed_yaw);
  g_speed_pid_processed_yaw_mdeg = 0L;
  g_speed_pid_processed_yaw_rate_mdps = 0L;
  g_speed_pid_processed_yaw_bias_mdps = 0L;
  g_speed_pid_processed_yaw_confidence_x1000 = 0U;
  g_speed_pid_processed_yaw_control_enabled = 0U;
  SCurveVelocityProfile_Init(&s_rdk_velocity_profile,
                             &s_rdk_velocity_profile_config,
                             0.0f);
#endif
#ifdef SPEED_PID_ENCODER_HEADING_HOLD_VARIANT
  ProcessedImuYaw_Init(&s_offline_processed_yaw);
  g_speed_pid_processed_yaw_mdeg = 0L;
  g_speed_pid_processed_yaw_rate_mdps = 0L;
  g_speed_pid_processed_yaw_bias_mdps = 0L;
  g_speed_pid_processed_yaw_confidence_x1000 = 0U;
  g_speed_pid_processed_yaw_control_enabled = 0U;
#endif
#ifdef SPEED_PID_IMU_SIDESLIP_VARIANT
  ImuSideslipObserver_Init(&s_sideslip_observer,
                           &s_sideslip_observer_config);
  s_sideslip_last_bias_sample_tick = 0U;
  g_speed_pid_lateral_accel_mg = 0L;
  g_speed_pid_lateral_bias_mg = 0L;
  g_speed_pid_lateral_residual_mg = 0L;
  g_speed_pid_roll_gravity_lateral_mg = 0L;
  g_speed_pid_lateral_velocity_mm_s = 0L;
  g_speed_pid_sideslip_angle_mdeg = 0L;
  g_speed_pid_suggested_heading_mdeg =
      SPEED_PID_SIDESLIP_BASE_HEADING_MDEG;
  g_speed_pid_sideslip_observation_active = 0U;
  g_speed_pid_sideslip_direction = 0;
  g_speed_pid_sideslip_consistent_ms = 0U;
#endif
  s_software_encoders_ready = false;
  for (index = 0U; index < 4U; ++index)
  {
    g_speed_pid_encoder[index] = 0;
    g_speed_pid_delta[index] = 0;
    g_speed_pid_speed_x100[index] = 0;
    g_speed_pid_raw_speed_x100[index] = 0;
#ifdef SPEED_PID_HYBRID_SPEED_VARIANT
    HybridSpeedEstimator_Init(&s_speed_estimator[index],
                              &s_speed_estimator_config);
#endif
    PidController_Init(&s_pid[index], SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD,
                       -SPEED_PID_INTEGRAL_LIMIT, SPEED_PID_INTEGRAL_LIMIT,
                       -SPEED_PID_CORRECTION_LIMIT, SPEED_PID_CORRECTION_LIMIT);
  }
  StopOutputs();
  if ((htim5.Instance != TIM5) || (htim2.Instance != TIM2) ||
      (htim3.Instance != TIM3) || (htim8.Instance != TIM8) ||
      (htim1.Instance != TIM1))
  {
    g_speed_pid_state = SPEED_PID_INIT_FAULT;
    return false;
  }
  if ((HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK) ||
      (HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL) != HAL_OK) ||
      (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK))
  {
    g_speed_pid_state = SPEED_PID_INIT_FAULT;
    StopOutputs();
    return false;
  }
  __HAL_TIM_SET_COUNTER(&htim8, 0U);
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  s_m2_counter = 0U;
  s_m4_counter = 0U;
  __HAL_GPIO_EXTI_CLEAR_IT(ENC1_A_Pin | ENC1_B_Pin);
  __HAL_GPIO_EXTI_CLEAR_IT(ENC3_A_Pin | ENC3_B_Pin);
  s_m1_previous_ab = ReadAb(ENC1_A_GPIO_Port, ENC1_A_Pin, ENC1_B_Pin);
  s_m3_previous_ab = ReadAb(ENC3_A_GPIO_Port, ENC3_A_Pin, ENC3_B_Pin);
  g_speed_pid_invalid_m1 = 0U;
  g_speed_pid_invalid_m3 = 0U;
  s_software_encoders_ready = true;
  s_start_sampled = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  s_start_stable = s_start_sampled;
  s_start_changed_ms = now;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
  s_red_sampled = HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin);
  s_red_stable = s_red_sampled;
  s_red_changed_ms = now;
  s_red_pressed_edge = false;
  g_speed_pid_button_action = SPEED_PID_BUTTON_ACTION_NONE;
  g_speed_pid_stage_completed_count = 0U;
#endif
  return true;
}

void MotorFourSpeedPid_Task(void)
{
  static const MotorFourSpeedPidState stall_state[4] =
      {SPEED_PID_M1_STALL, SPEED_PID_M2_STALL,
       SPEED_PID_M3_STALL, SPEED_PID_M4_STALL};
  uint32_t now = HAL_GetTick();
  unsigned int index;
  UpdateButtons(now);
  if (SafetyButtonPressed())
  {
    MotorFourSpeedPid_EmergencyStop();
    return;
  }
#ifdef SPEED_PID_OFFLINE_BUTTON_CALIBRATION_VARIANT
#ifdef SPEED_PID_REPEATABLE_BUTTON_VARIANT
  if ((g_speed_pid_state == SPEED_PID_COMPLETE) &&
      s_start_pressed_edge)
  {
    /* 只允许正常完成后开启下一轮；故障/急停仍保持锁止并要求复位。 */
    StopOutputs();
    SetLeftRightTargets(0.0f, 0.0f);
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
    g_speed_pid_button_action = SPEED_PID_BUTTON_ACTION_NONE;
#endif
    g_speed_pid_state = SPEED_PID_WAITING_IMU;
    OnboardImuTest_RequestCalibration();
    return;
  }
#endif
  if ((g_speed_pid_state == SPEED_PID_WAITING_IMU) && s_start_pressed_edge)
  {
    /* 第一次PB3只开始IMU校准；必须松开并再次按下才可能启动电机。 */
    OnboardImuTest_RequestCalibration();
    return;
  }
#endif
  if (g_speed_pid_state == SPEED_PID_RUNNING)
  {
    if (g_onboard_imu_test_state != ONBOARD_IMU_TEST_READY)
    {
      Finish(SPEED_PID_IMU_FAULT, (uint32_t)(now - s_run_started_ms));
      return;
    }
#ifndef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
    if (s_start_pressed_edge)
    {
      MotorFourSpeedPid_EmergencyStop();
      return;
    }
#endif
    g_speed_pid_elapsed_ms = (uint32_t)(now - s_run_started_ms);
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
    if (ButtonRouteIsPause())
    {
      if (g_speed_pid_elapsed_ms >= CurrentRunTimeoutMs())
      {
        Finish(SPEED_PID_TIMEOUT, CurrentRunTimeoutMs());
        return;
      }
      if ((uint32_t)(now - s_button_route_phase_started_ms) >=
          SPEED_PID_BUTTON_ROUTE_PAUSE_MS)
      {
        if (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_PAUSE_1)
        {
          BeginButtonRouteTurn(now, false);
        }
        else if (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_PAUSE_2)
        {
          BeginButtonRouteDistance(now, SPEED_PID_BUTTON_ROUTE_FORWARD_2,
                                   false);
        }
        else if (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_PAUSE_3)
        {
          BeginButtonRouteDistance(now, SPEED_PID_BUTTON_ROUTE_REVERSE_2,
                                   true);
        }
        else if (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_PAUSE_4)
        {
          BeginButtonRouteTurn(now, true);
        }
        else
        {
          BeginButtonRouteDistance(now, SPEED_PID_BUTTON_ROUTE_REVERSE_1,
                                   true);
        }
      }
      return;
    }
#endif
#ifdef SPEED_PID_IDENTIFICATION_VARIANT
    if (UpdateIdentificationStep(now))
    {
      return;
    }
#endif
#ifdef SPEED_PID_FEEDFORWARD_VALIDATION_VARIANT
    if (UpdateFeedforwardValidationStep(now))
    {
      return;
    }
#endif
#ifdef SPEED_PID_L_PATH_VARIANT
    if ((g_speed_pid_pivot_phase == SPEED_PID_L_PATH_PAUSE_1) ||
        (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_PAUSE_2) ||
        (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_PAUSE_3) ||
        (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_PAUSE_4) ||
        (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_PAUSE_5))
    {
      if (g_speed_pid_elapsed_ms >= SPEED_PID_RUN_MS)
      {
        Finish(SPEED_PID_TIMEOUT, SPEED_PID_RUN_MS);
        return;
      }
      if ((uint32_t)(now - s_l_path_phase_started_ms) >=
          SPEED_PID_L_PATH_PAUSE_MS)
      {
        if (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_PAUSE_1)
        {
          BeginLPathTurn(now);
        }
        else if (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_PAUSE_2)
        {
          BeginLPathFinalForward(now);
        }
        else if (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_PAUSE_3)
        {
          BeginLPathReverse(now, SPEED_PID_L_PATH_REVERSE_2);
        }
        else if (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_PAUSE_4)
        {
          BeginLPathRightTurn(now);
        }
        else
        {
          BeginLPathReverse(now, SPEED_PID_L_PATH_REVERSE_1);
        }
      }
      return;
    }
#endif
#ifdef SPEED_PID_FORWARD_REVERSE_VARIANT
    if (g_speed_pid_pivot_phase == SPEED_PID_SEQUENCE_PAUSE)
    {
      if (g_speed_pid_elapsed_ms >= SPEED_PID_RUN_MS)
      {
        Finish(SPEED_PID_TIMEOUT, SPEED_PID_RUN_MS);
        return;
      }
      if ((uint32_t)(now - s_sequence_phase_started_ms) >=
          SPEED_PID_DIRECTION_CHANGE_PAUSE_MS)
      {
        BeginSequenceReverse(now);
      }
      return;
    }
#endif
#ifdef SPEED_PID_ARC_RETURN_VARIANT
    if (g_speed_pid_pivot_phase == SPEED_PID_ARC_RETURN_PAUSE)
    {
      if (g_speed_pid_elapsed_ms >= SPEED_PID_RUN_MS)
      {
        Finish(SPEED_PID_TIMEOUT, SPEED_PID_RUN_MS);
        return;
      }
      if ((uint32_t)(now - s_arc_return_phase_started_ms) >=
          SPEED_PID_ARC_RETURN_PAUSE_MS)
      {
        BeginArcReturnReverse(now);
      }
      return;
    }
#endif
#ifdef SPEED_PID_PIVOT_LEFT_VARIANT
    if (g_speed_pid_pivot_phase == SPEED_PID_PIVOT_PAUSE)
    {
      if (g_speed_pid_elapsed_ms >= SPEED_PID_RUN_MS)
      {
        Finish(SPEED_PID_COMPLETE, SPEED_PID_RUN_MS);
        return;
      }
      if ((uint32_t)(now - s_pivot_phase_started_ms) >=
          SPEED_PID_PIVOT_REVERSAL_PAUSE_MS)
      {
        BeginPivotClockwise(now);
      }
      return;
    }
#endif
    UpdateControl(now);
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
    if (s_rdk_distance_active &&
        DistanceProfileController_IsComplete(
            &s_rdk_distance_profile,
            g_speed_pid_distance_progress_counts))
    {
      s_rdk_distance_active = false;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
      if (ButtonRouteIsSelected())
      {
        if (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_FORWARD_1)
        {
          EnterButtonRoutePause(now, SPEED_PID_BUTTON_ROUTE_PAUSE_1);
          return;
        }
        if (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_FORWARD_2)
        {
          EnterButtonRoutePause(now, SPEED_PID_BUTTON_ROUTE_PAUSE_3);
          return;
        }
        if (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_REVERSE_2)
        {
          EnterButtonRoutePause(now, SPEED_PID_BUTTON_ROUTE_PAUSE_4);
          return;
        }
        if (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_REVERSE_1)
        {
          ++g_speed_pid_stage_completed_count;
          Finish(SPEED_PID_COMPLETE, g_speed_pid_elapsed_ms);
          return;
        }
      }
#endif
      Finish(SPEED_PID_COMPLETE, g_speed_pid_elapsed_ms);
      return;
    }
#endif
#ifdef SPEED_PID_DISTANCE_VARIANT
#ifdef SPEED_PID_L_PATH_VARIANT
    if ((g_speed_pid_pivot_phase != SPEED_PID_L_PATH_TURN_LEFT) &&
        (g_speed_pid_pivot_phase != SPEED_PID_L_PATH_TURN_RIGHT) &&
        DistanceProfileController_IsComplete(
            &s_distance_profile, g_speed_pid_distance_progress_counts))
#else
    if (DistanceProfileController_IsComplete(
            &s_distance_profile, g_speed_pid_distance_progress_counts))
#endif
    {
#ifdef SPEED_PID_L_PATH_VARIANT
      if (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_FORWARD_1)
      {
        StopOutputs();
        SetLeftRightTargets(0.0f, 0.0f);
        g_speed_pid_yaw_target_mdps = 0L;
        g_speed_pid_pivot_phase = SPEED_PID_L_PATH_PAUSE_1;
        s_l_path_phase_started_ms = now;
        return;
      }
      if (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_FORWARD_2)
      {
        StopOutputs();
        SetLeftRightTargets(0.0f, 0.0f);
        g_speed_pid_yaw_target_mdps = 0L;
        g_speed_pid_pivot_phase = SPEED_PID_L_PATH_PAUSE_3;
        s_l_path_phase_started_ms = now;
        return;
      }
      if (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_REVERSE_2)
      {
        StopOutputs();
        SetLeftRightTargets(0.0f, 0.0f);
        g_speed_pid_yaw_target_mdps = 0L;
        g_speed_pid_pivot_phase = SPEED_PID_L_PATH_PAUSE_4;
        s_l_path_phase_started_ms = now;
        return;
      }
#endif
#ifdef SPEED_PID_FORWARD_REVERSE_VARIANT
      if (g_speed_pid_pivot_phase == SPEED_PID_SEQUENCE_FORWARD)
      {
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
        SCurveVelocityProfile_Stop(&s_velocity_profile);
#endif
        StopOutputs();
        SetLeftRightTargets(0.0f, 0.0f);
        g_speed_pid_yaw_target_mdps = 0L;
        g_speed_pid_pivot_phase = SPEED_PID_SEQUENCE_PAUSE;
        s_sequence_phase_started_ms = now;
        return;
      }
#endif
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
      SCurveVelocityProfile_Stop(&s_velocity_profile);
#endif
      Finish(SPEED_PID_COMPLETE, g_speed_pid_elapsed_ms);
      return;
    }
#endif
#ifdef SPEED_PID_PIVOT_LEFT_VARIANT
    if (YawAngleController_IsComplete(
            &s_yaw_angle_controller, g_speed_pid_angle_relative_mdeg))
    {
      if (g_speed_pid_pivot_phase == SPEED_PID_PIVOT_CCW)
      {
        StopOutputs();
        SetLeftRightTargets(0.0f, 0.0f);
        g_speed_pid_yaw_target_mdps = 0L;
        g_speed_pid_pivot_phase = SPEED_PID_PIVOT_PAUSE;
        s_pivot_phase_started_ms = now;
        return;
      }
      if (g_speed_pid_pivot_phase == SPEED_PID_PIVOT_CW)
      {
        Finish(SPEED_PID_COMPLETE, g_speed_pid_elapsed_ms);
        return;
      }
    }
#endif
#ifdef SPEED_PID_L_PATH_VARIANT
    if (((g_speed_pid_pivot_phase == SPEED_PID_L_PATH_TURN_LEFT) ||
         (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_TURN_RIGHT)) &&
        YawAngleController_IsComplete(
            &s_yaw_angle_controller, g_speed_pid_angle_relative_mdeg))
    {
      StopOutputs();
      SetLeftRightTargets(0.0f, 0.0f);
      g_speed_pid_yaw_target_mdps = 0L;
      if (g_speed_pid_pivot_phase == SPEED_PID_L_PATH_TURN_LEFT)
      {
        g_speed_pid_pivot_phase = SPEED_PID_L_PATH_PAUSE_2;
      }
      else
      {
        g_speed_pid_pivot_phase = SPEED_PID_L_PATH_PAUSE_5;
      }
      s_l_path_phase_started_ms = now;
      return;
    }
#endif
#ifdef SPEED_PID_ARC_RETURN_VARIANT
    if (YawAngleController_IsComplete(
            &s_yaw_angle_controller, g_speed_pid_angle_relative_mdeg))
    {
      if (g_speed_pid_pivot_phase == SPEED_PID_ARC_RETURN_FORWARD)
      {
        StopOutputs();
        SetLeftRightTargets(0.0f, 0.0f);
        g_speed_pid_yaw_target_mdps = 0L;
        /* 停车阶段不允许RDK继续积分上一周期的速度。 */
        for (index = 0U; index < 4U; ++index)
        {
          g_speed_pid_speed_x100[index] = 0L;
          g_speed_pid_raw_speed_x100[index] = 0L;
        }
        g_speed_pid_pivot_phase = SPEED_PID_ARC_RETURN_PAUSE;
        s_arc_return_phase_started_ms = now;
        return;
      }
      if (g_speed_pid_pivot_phase == SPEED_PID_ARC_RETURN_REVERSE)
      {
        Finish(SPEED_PID_COMPLETE, g_speed_pid_elapsed_ms);
        return;
      }
    }
#endif
#if defined(SPEED_PID_YAW_ANGLE_VARIANT) && \
    !defined(SPEED_PID_HEADING_HOLD_VARIANT) && \
    !defined(SPEED_PID_PIVOT_LEFT_VARIANT) && \
    !defined(SPEED_PID_ARC_RETURN_VARIANT)
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
    if (ButtonRouteIsTurning() &&
        YawAngleController_IsComplete(
            &s_yaw_angle_controller, g_speed_pid_angle_relative_mdeg))
#else
    if (YawAngleController_IsComplete(
            &s_yaw_angle_controller, g_speed_pid_angle_relative_mdeg))
#endif
    {
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
      if (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_ROUTE_TURN_LEFT)
      {
        EnterButtonRoutePause(now, SPEED_PID_BUTTON_ROUTE_PAUSE_2);
      }
#ifdef SPEED_PID_BUTTON_REVERSE_LEFT_TEST_VARIANT
      else if (g_speed_pid_pivot_phase == SPEED_PID_BUTTON_REVERSE_LEFT_TEST)
      {
        ++g_speed_pid_stage_completed_count;
        Finish(SPEED_PID_COMPLETE, g_speed_pid_elapsed_ms);
      }
#endif
      else
      {
        EnterButtonRoutePause(now, SPEED_PID_BUTTON_ROUTE_PAUSE_5);
      }
#else
      Finish(SPEED_PID_COMPLETE, g_speed_pid_elapsed_ms);
#endif
      return;
    }
#endif
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
    if ((uint32_t)(now - s_stall_window_ms) >= SPEED_PID_REMOTE_STALL_MS)
#else
    if ((uint32_t)(now - s_stall_window_ms) >= SPEED_PID_STALL_MS)
#endif
    {
      for (index = 0U; index < 4U; ++index)
      {
        if (s_target_counts[index] <= 0.1f)
        {
          s_forward_counts[index] = 0;
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
          s_remote_expected_counts[index] = 0.0f;
#endif
          continue;
        }
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
        int32_t minimum = (int32_t)(s_remote_expected_counts[index] *
            (float)SPEED_PID_REMOTE_MIN_PROGRESS_PERCENT / 100.0f);
        if (minimum < SPEED_PID_REMOTE_MIN_PROGRESS_COUNTS)
        {
          minimum = SPEED_PID_REMOTE_MIN_PROGRESS_COUNTS;
        }
#else
        int32_t minimum = (int32_t)(s_target_counts[index] *
            ((float)SPEED_PID_STALL_MS / (float)SPEED_PID_SAMPLE_MS) *
            (float)SPEED_PID_MIN_PROGRESS_PERCENT / 100.0f);
        if (minimum < 20) { minimum = 20; }
#endif
#ifdef SPEED_PID_IDENTIFICATION_VARIANT
        if (s_identification_pwm <= SPEED_PID_IDENT_LOW_PWM_NO_MOTION_LIMIT)
        {
          s_forward_counts[index] = 0;
          continue;
        }
#endif
        if (s_forward_counts[index] < minimum)
        {
          Finish(stall_state[index], g_speed_pid_elapsed_ms);
          return;
        }
        s_forward_counts[index] = 0;
#ifdef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
        s_remote_expected_counts[index] = 0.0f;
#endif
      }
      s_stall_window_ms = now;
    }
#ifndef SPEED_PID_CONTINUOUS_REMOTE_VARIANT
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
    if (g_speed_pid_elapsed_ms >= CurrentRunTimeoutMs())
#else
    if (g_speed_pid_elapsed_ms >= SPEED_PID_RUN_MS)
#endif
    {
#if defined(SPEED_PID_DISTANCE_VARIANT) || \
    defined(SPEED_PID_B_EFF_CALIBRATION_VARIANT) || \
    defined(SPEED_PID_ARC_RETURN_VARIANT) || \
    defined(SPEED_PID_RDK_ACTIVE_VARIANT)
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
      Finish(SPEED_PID_TIMEOUT, CurrentRunTimeoutMs());
#else
      Finish(SPEED_PID_TIMEOUT, SPEED_PID_RUN_MS);
#endif
#else
      Finish(SPEED_PID_COMPLETE, SPEED_PID_RUN_MS);
#endif
    }
#endif
    return;
  }
  if ((g_speed_pid_state == SPEED_PID_WAITING_IMU) &&
      (g_onboard_imu_test_state == ONBOARD_IMU_TEST_READY)
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
      && s_rdk_link_ready
#endif
     )
  {
    g_speed_pid_state = SPEED_PID_WAITING_START;
#ifdef SPEED_PID_REMOTE_AUTO_ARM_VARIANT
    /* 留出一次短鸣的时间，再自动进入可遥控状态。 */
    s_remote_auto_arm_ready_ms = now;
#endif
    return;
  }
#ifdef SPEED_PID_IMU_SIDESLIP_VARIANT
  if ((g_speed_pid_state == SPEED_PID_WAITING_START) &&
      g_onboard_imu_test_sample.valid &&
      (g_onboard_imu_test_sample.sample_tick_ms !=
       s_sideslip_last_bias_sample_tick))
  {
    s_sideslip_last_bias_sample_tick =
        g_onboard_imu_test_sample.sample_tick_ms;
    g_speed_pid_lateral_accel_mg =
        g_onboard_imu_test_sample.accel_cal_x_mg;
    ImuSideslipObserver_UpdateStationaryBias(
        &s_sideslip_observer, g_speed_pid_lateral_accel_mg);
    g_speed_pid_lateral_bias_mg =
        (int32_t)s_sideslip_observer.lateral_bias_mg;
  }
#endif
#ifdef SPEED_PID_REMOTE_AUTO_ARM_VARIANT
  if ((g_speed_pid_state == SPEED_PID_WAITING_START) && s_rdk_link_ready &&
      ((uint32_t)(now - s_remote_auto_arm_ready_ms) >= 400U))
  {
    /* 电脑遥控专用门控：板载IMU已READY且经过认证的RDK心跳已建立后，
     * 自动进入RUNNING待机。Start()仍以零目标和PWM0开始；只有后续合法
     * 速度帧才会运动。通信/运动看门狗、急停、堵转和IMU故障保护不变。 */
    Start(now);
  }
#elif defined(SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT)
#ifdef SPEED_PID_BUTTON_REVERSE_LEFT_TEST_VARIANT
  if ((g_speed_pid_state == SPEED_PID_WAITING_START) &&
      s_red_pressed_edge && (s_start_stable == GPIO_PIN_SET)
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
      && s_rdk_link_ready
#endif
     )
  {
    /* Mode76中PB3只用于IMU校准；校准完成后只有PB4能启动倒车左转。 */
    g_speed_pid_button_action = SPEED_PID_BUTTON_ACTION_ROUTE_2M_L_RETURN;
    Start(now);
  }
#else
  if ((g_speed_pid_state == SPEED_PID_WAITING_START) &&
      (s_start_pressed_edge != s_red_pressed_edge) &&
      (s_start_stable == GPIO_PIN_SET || s_red_stable == GPIO_PIN_SET)
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
      && s_rdk_link_ready
#endif
     )
  {
    if (s_start_pressed_edge)
    {
      g_speed_pid_button_action = SPEED_PID_BUTTON_ACTION_STRAIGHT_4M;
    }
    else
    {
      g_speed_pid_button_action =
          SPEED_PID_BUTTON_ACTION_ROUTE_2M_L_RETURN;
    }
    Start(now);
  }
#endif
#else
  if ((g_speed_pid_state == SPEED_PID_WAITING_START) && s_start_pressed_edge
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
      && s_rdk_link_ready
#endif
     )
  {
    Start(now);
  }
#endif
}
