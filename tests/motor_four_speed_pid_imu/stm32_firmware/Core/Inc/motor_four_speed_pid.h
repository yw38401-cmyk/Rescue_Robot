#ifndef MOTOR_FOUR_SPEED_PID_H
#define MOTOR_FOUR_SPEED_PID_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

#define SPEED_PID_SAMPLE_MS              20U
#define SPEED_PID_DEBOUNCE_MS            30U
#ifndef SPEED_PID_RUN_MS
#define SPEED_PID_RUN_MS              10000U
#endif
#define SPEED_PID_STALL_MS              600U
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
#ifndef SPEED_PID_BUTTON_STRAIGHT_RUN_MS
#define SPEED_PID_BUTTON_STRAIGHT_RUN_MS 30000U
#endif
#ifndef SPEED_PID_BUTTON_ROUTE_RUN_MS
/* PB4路线含四段2 m直线、两次90度转向和五次换向静止。 */
#define SPEED_PID_BUTTON_ROUTE_RUN_MS    60000U
#endif
#ifndef SPEED_PID_BUTTON_ROUTE_DISTANCE_MM
#define SPEED_PID_BUTTON_ROUTE_DISTANCE_MM 2000U
#endif
#ifndef SPEED_PID_BUTTON_ROUTE_SPEED_MM_S
#define SPEED_PID_BUTTON_ROUTE_SPEED_MM_S 300U
#endif
#ifndef SPEED_PID_BUTTON_ROUTE_PAUSE_MS
#define SPEED_PID_BUTTON_ROUTE_PAUSE_MS 800U
#endif
#ifndef SPEED_PID_BUTTON_TURN_INNER_SPEED_COUNTS
/* PB4紧凑左转时内侧轮保持低速滚动，避免单侧静止轮胎把外侧电机憋停。 */
#define SPEED_PID_BUTTON_TURN_INNER_SPEED_COUNTS 6.0f
#endif
#ifndef SPEED_PID_BUTTON_TURN_OUTER_MIN_SPEED_COUNTS
/* 未达到90度前，外侧轮必须始终快于内侧轮，否则末段会失去左转差速。 */
#define SPEED_PID_BUTTON_TURN_OUTER_MIN_SPEED_COUNTS 10.0f
#endif
#ifndef SPEED_PID_BUTTON_TURN_CONTROL_TARGET_MDEG
/* 默认等于通用角度目标；Mode75工程可单独补偿电机振动下的动态yaw比例。 */
#define SPEED_PID_BUTTON_TURN_CONTROL_TARGET_MDEG SPEED_PID_ANGLE_TARGET_MDEG
#endif
#ifndef SPEED_PID_BUTTON_TURN_MAX_PWM_COUNTS
/* 只在PB4转向期间使用；PB3直线仍保持全局240上限。 */
#define SPEED_PID_BUTTON_TURN_MAX_PWM_COUNTS 300U
#endif
#endif
#ifndef SPEED_PID_TARGET_COUNTS
#define SPEED_PID_TARGET_COUNTS          30.0f
#endif
#ifndef SPEED_PID_TARGET_X100
#define SPEED_PID_TARGET_X100              3000
#endif
#ifndef SPEED_PID_LEFT_TARGET_COUNTS
#define SPEED_PID_LEFT_TARGET_COUNTS     SPEED_PID_TARGET_COUNTS
#endif
#ifndef SPEED_PID_RIGHT_TARGET_COUNTS
#define SPEED_PID_RIGHT_TARGET_COUNTS    SPEED_PID_TARGET_COUNTS
#endif
#ifndef SPEED_PID_LEFT_TARGET_X100
#define SPEED_PID_LEFT_TARGET_X100       3000
#endif
#ifndef SPEED_PID_RIGHT_TARGET_X100
#define SPEED_PID_RIGHT_TARGET_X100      3000
#endif
#define SPEED_PID_FEEDFORWARD_PWM       130.0f
#ifndef SPEED_PID_KP
#define SPEED_PID_KP                      2.0f
#endif
#ifndef SPEED_PID_KP_X100
#define SPEED_PID_KP_X100                   200
#endif
#ifndef SPEED_PID_KI
#define SPEED_PID_KI                      0.0f
#endif
#ifndef SPEED_PID_KI_X100
#define SPEED_PID_KI_X100                    0
#endif
#define SPEED_PID_KD                      0.0f
#ifndef SPEED_PID_MODE_ID
#define SPEED_PID_MODE_ID                    0
#endif
#ifdef SPEED_PID_YAW_RATE_VARIANT
#ifndef SPEED_PID_YAW_TARGET_MDPS
#define SPEED_PID_YAW_TARGET_MDPS          4000L
#endif
#ifndef SPEED_PID_YAW_FEEDFORWARD_DIFF
#define SPEED_PID_YAW_FEEDFORWARD_DIFF       8.0f
#endif
#ifndef SPEED_PID_YAW_KP_COUNTS_PER_DPS
#define SPEED_PID_YAW_KP_COUNTS_PER_DPS      1.0f
#endif
#ifndef SPEED_PID_YAW_KP_X100
#define SPEED_PID_YAW_KP_X100                 100
#endif
#ifndef SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND
#define SPEED_PID_YAW_KI_COUNTS_PER_DPS_SECOND 0.0f
#endif
#ifndef SPEED_PID_YAW_KI_X100
#define SPEED_PID_YAW_KI_X100                   0
#endif
#ifndef SPEED_PID_YAW_INTEGRAL_LIMIT
#define SPEED_PID_YAW_INTEGRAL_LIMIT          4.0f
#endif
#ifndef SPEED_PID_YAW_INTEGRAL_ZONE_DPS
#define SPEED_PID_YAW_INTEGRAL_ZONE_DPS       1.0f
#endif
#ifndef SPEED_PID_YAW_MAX_DIFF_COUNTS
#define SPEED_PID_YAW_MAX_DIFF_COUNTS       10.0f
#endif
#ifndef SPEED_PID_YAW_FILTER_ALPHA
#define SPEED_PID_YAW_FILTER_ALPHA            0.2f
#endif
#else
#define SPEED_PID_YAW_TARGET_MDPS             0L
#define SPEED_PID_YAW_KP_X100                   0
#define SPEED_PID_YAW_KI_X100                   0
#endif
#ifdef SPEED_PID_YAW_ANGLE_VARIANT
#ifndef SPEED_PID_ANGLE_TARGET_MDEG
#define SPEED_PID_ANGLE_TARGET_MDEG          30000L
#endif
#ifndef SPEED_PID_ANGLE_TOLERANCE_MDEG
#define SPEED_PID_ANGLE_TOLERANCE_MDEG        1000L
#endif
#ifndef SPEED_PID_ANGLE_KP_MDPS_PER_MDEG
#define SPEED_PID_ANGLE_KP_MDPS_PER_MDEG        1.0f
#endif
#ifndef SPEED_PID_ANGLE_KP_X100
#define SPEED_PID_ANGLE_KP_X100                 100
#endif
#ifndef SPEED_PID_ANGLE_MAX_RATE_MDPS
#define SPEED_PID_ANGLE_MAX_RATE_MDPS          8000L
#endif
#ifndef SPEED_PID_YAW_FEEDFORWARD_PER_DPS
#define SPEED_PID_YAW_FEEDFORWARD_PER_DPS        1.5f
#endif
#else
#define SPEED_PID_ANGLE_TARGET_MDEG                0L
#define SPEED_PID_ANGLE_KP_X100                     0
#endif
#define SPEED_PID_MAX_PWM_COUNTS        240U
#ifndef SPEED_PID_CORRECTION_LIMIT
#define SPEED_PID_CORRECTION_LIMIT       80.0f
#endif
#define SPEED_PID_INTEGRAL_LIMIT        100.0f

#ifdef SPEED_PID_IMU_SIDESLIP_VARIANT
#ifndef SPEED_PID_SIDESLIP_COUNTS_PER_MM
#define SPEED_PID_SIDESLIP_COUNTS_PER_MM              7.067f
#endif
#ifndef SPEED_PID_SIDESLIP_BASE_HEADING_MDEG
#define SPEED_PID_SIDESLIP_BASE_HEADING_MDEG           2000L
#endif
#ifndef SPEED_PID_SIDESLIP_MIN_HEADING_MDEG
#define SPEED_PID_SIDESLIP_MIN_HEADING_MDEG            1000L
#endif
#ifndef SPEED_PID_SIDESLIP_MAX_HEADING_MDEG
#define SPEED_PID_SIDESLIP_MAX_HEADING_MDEG            4000L
#endif
#ifndef SPEED_PID_SIDESLIP_ACCEL_FILTER_ALPHA
#define SPEED_PID_SIDESLIP_ACCEL_FILTER_ALPHA           0.12f
#endif
#ifndef SPEED_PID_SIDESLIP_BIAS_FILTER_ALPHA
#define SPEED_PID_SIDESLIP_BIAS_FILTER_ALPHA            0.02f
#endif
#ifndef SPEED_PID_SIDESLIP_ACCEL_DEADZONE_MG
#define SPEED_PID_SIDESLIP_ACCEL_DEADZONE_MG            8.0f
#endif
#ifndef SPEED_PID_SIDESLIP_VELOCITY_LEAK_TIME_S
#define SPEED_PID_SIDESLIP_VELOCITY_LEAK_TIME_S         8.0f
#endif
#ifndef SPEED_PID_SIDESLIP_MAX_VELOCITY_MM_S
#define SPEED_PID_SIDESLIP_MAX_VELOCITY_MM_S           50.0f
#endif
#ifndef SPEED_PID_SIDESLIP_MIN_FORWARD_MM_S
#define SPEED_PID_SIDESLIP_MIN_FORWARD_MM_S           120.0f
#endif
#ifndef SPEED_PID_SIDESLIP_VELOCITY_DEADZONE_MM_S
#define SPEED_PID_SIDESLIP_VELOCITY_DEADZONE_MM_S      12.0f
#endif
#ifndef SPEED_PID_SIDESLIP_CONFIRMATION_MS
#define SPEED_PID_SIDESLIP_CONFIRMATION_MS              500U
#endif
#ifndef SPEED_PID_SIDESLIP_ADAPT_GAIN_MDEG_S_PER_MM_S
#define SPEED_PID_SIDESLIP_ADAPT_GAIN_MDEG_S_PER_MM_S  20.0f
#endif
#ifndef SPEED_PID_SIDESLIP_HEADING_SLEW_MDEG_S
#define SPEED_PID_SIDESLIP_HEADING_SLEW_MDEG_S        400.0f
#endif
#ifndef SPEED_PID_SIDESLIP_ENABLE_DELAY_MS
#define SPEED_PID_SIDESLIP_ENABLE_DELAY_MS             3000U
#endif
#ifndef SPEED_PID_SIDESLIP_RUNNING_BIAS_ALPHA
#define SPEED_PID_SIDESLIP_RUNNING_BIAS_ALPHA            0.0f
#endif
#ifndef SPEED_PID_SIDESLIP_RUNNING_BIAS_LIMIT_MG
#define SPEED_PID_SIDESLIP_RUNNING_BIAS_LIMIT_MG        120.0f
#endif
#ifndef SPEED_PID_SIDESLIP_ROLL_CORRECTION_ALPHA
#define SPEED_PID_SIDESLIP_ROLL_CORRECTION_ALPHA          0.0f
#endif
#if defined(SPEED_PID_SIDESLIP_DISTANCE_FLOOR_VARIANT) || \
    defined(SPEED_PID_DISTANCE_HEADING_SCHEDULE_VARIANT)
/* 四编码器无法直接测出横移，但行驶进度不会像横向加速度积分那样漂移。
 * 这里用已通过实车验证的2~4度区间建立单向安全下限：IMU确认右滑时
 * 仍可提前增加建议角，后段错误的反向估计却不能撤销已经建立的补偿。 */
#ifndef SPEED_PID_SIDESLIP_FLOOR_START_COUNTS
#define SPEED_PID_SIDESLIP_FLOOR_START_COUNTS          7500L
#endif
#ifndef SPEED_PID_SIDESLIP_FLOOR_FULL_COUNTS
#define SPEED_PID_SIDESLIP_FLOOR_FULL_COUNTS          22000L
#endif
#endif
#endif

#ifdef SPEED_PID_TERMINAL_HEADING_TAPER_VARIANT
#ifndef SPEED_PID_TERMINAL_HEADING_FULL_SPEED_COUNTS
#define SPEED_PID_TERMINAL_HEADING_FULL_SPEED_COUNTS    12.0f
#endif
#endif

#ifdef SPEED_PID_B_EFF_CALIBRATION_VARIANT
#ifndef SPEED_PID_B_EFF_PHASE
#define SPEED_PID_B_EFF_PHASE             100U
#endif
#endif

#ifdef SPEED_PID_HIGH_SPEED_STOP_VARIANT
#ifndef SPEED_PID_HIGH_SPEED_STOP_PHASE
#define SPEED_PID_HIGH_SPEED_STOP_PHASE       110U
#endif
#endif

#ifdef SPEED_PID_DISTANCE_VARIANT
#ifndef SPEED_PID_DISTANCE_TARGET_COUNTS
#define SPEED_PID_DISTANCE_TARGET_COUNTS       7000L
#endif
#ifndef SPEED_PID_DISTANCE_SLOWDOWN_COUNTS
#define SPEED_PID_DISTANCE_SLOWDOWN_COUNTS     1800L
#endif
#ifndef SPEED_PID_DISTANCE_ACCELERATION_MS
#define SPEED_PID_DISTANCE_ACCELERATION_MS      400U
#endif
#ifndef SPEED_PID_DISTANCE_MIN_SPEED_COUNTS
#define SPEED_PID_DISTANCE_MIN_SPEED_COUNTS      10.0f
#endif
#ifdef SPEED_PID_S_CURVE_DISTANCE_VARIANT
#ifndef SPEED_PID_S_CURVE_MAX_ACCELERATION
#define SPEED_PID_S_CURVE_MAX_ACCELERATION        60.0f
#endif
#ifndef SPEED_PID_S_CURVE_MAX_JERK
#define SPEED_PID_S_CURVE_MAX_JERK               300.0f
#endif
#endif
#endif

#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
/* Mode72 normal velocity commands use a jerk-limited S-curve in wheel-speed
 * units (encoder counts per 20 ms).  Safety stops do not use these limits. */
#ifndef SPEED_PID_RDK_S_CURVE_MAX_ACCELERATION
#define SPEED_PID_RDK_S_CURVE_MAX_ACCELERATION    60.0f
#endif
#ifndef SPEED_PID_RDK_S_CURVE_MAX_JERK
#define SPEED_PID_RDK_S_CURVE_MAX_JERK           300.0f
#endif
#endif

typedef enum
{
  SPEED_PID_WAITING_IMU = 0,
  SPEED_PID_WAITING_START = 1,
  SPEED_PID_RUNNING = 2,
  SPEED_PID_COMPLETE = 3,
  SPEED_PID_ABORTED = 4,
  SPEED_PID_M1_STALL = 5,
  SPEED_PID_M2_STALL = 6,
  SPEED_PID_M3_STALL = 7,
  SPEED_PID_M4_STALL = 8,
  SPEED_PID_IMU_FAULT = 9,
  SPEED_PID_INIT_FAULT = 10,
  SPEED_PID_TIMEOUT = 11,
  SPEED_PID_LOW_VOLTAGE = 12
} MotorFourSpeedPidState;

#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
typedef enum
{
  SPEED_PID_BUTTON_ACTION_NONE = 0,
  SPEED_PID_BUTTON_ACTION_STRAIGHT_4M = 1,
  SPEED_PID_BUTTON_ACTION_ROUTE_2M_L_RETURN = 2
} MotorFourSpeedPidButtonAction;
#endif

extern volatile MotorFourSpeedPidState g_speed_pid_state;
extern volatile uint32_t g_speed_pid_elapsed_ms;
extern volatile int32_t g_speed_pid_encoder[4];
extern volatile int32_t g_speed_pid_delta[4];
extern volatile int32_t g_speed_pid_speed_x100[4];
extern volatile int32_t g_speed_pid_raw_speed_x100[4];
extern volatile uint16_t g_speed_pid_pwm[4];
extern volatile int32_t g_speed_pid_left_target_x100;
extern volatile int32_t g_speed_pid_right_target_x100;
extern volatile int32_t g_speed_pid_yaw_filtered_mdps;
extern volatile int32_t g_speed_pid_yaw_target_mdps;
extern volatile int32_t g_speed_pid_yaw_difference_x100;
extern volatile int32_t g_speed_pid_yaw_integral_x100;
extern volatile int32_t g_speed_pid_angle_target_mdeg;
extern volatile int32_t g_speed_pid_angle_relative_mdeg;
/*
 * 测试阶段编号会跨越多个调试批次，现已超过 255。
 * 使用 uint16_t，避免编译期宏（例如 phase=260）赋值时静默回绕。
 */
extern volatile uint16_t g_speed_pid_pivot_phase;
#ifdef SPEED_PID_BUTTON_MODE_SELECTOR_VARIANT
extern volatile MotorFourSpeedPidButtonAction g_speed_pid_button_action;
/* PB4每完成一个动作段递增；主循环据此非阻塞短鸣，最终段使用完成长鸣。 */
extern volatile uint32_t g_speed_pid_stage_completed_count;
#endif
extern volatile uint32_t g_speed_pid_invalid_m1;
extern volatile uint32_t g_speed_pid_invalid_m3;
extern volatile int32_t g_speed_pid_distance_target_counts;
extern volatile int32_t g_speed_pid_distance_progress_counts;
extern volatile int32_t g_speed_pid_distance_remaining_counts;
extern volatile int32_t g_speed_pid_profile_target_x100;
#if defined(SPEED_PID_RDK_ACTIVE_VARIANT) || \
    defined(SPEED_PID_ENCODER_HEADING_HOLD_VARIANT)
extern volatile int32_t g_speed_pid_processed_yaw_mdeg;
extern volatile int32_t g_speed_pid_processed_yaw_rate_mdps;
extern volatile int32_t g_speed_pid_processed_yaw_bias_mdps;
extern volatile uint16_t g_speed_pid_processed_yaw_confidence_x1000;
extern volatile uint8_t g_speed_pid_processed_yaw_control_enabled;
#endif
#ifdef SPEED_PID_IMU_SIDESLIP_VARIANT
extern volatile int32_t g_speed_pid_lateral_accel_mg;
extern volatile int32_t g_speed_pid_lateral_bias_mg;
extern volatile int32_t g_speed_pid_lateral_residual_mg;
extern volatile int32_t g_speed_pid_roll_gravity_lateral_mg;
extern volatile int32_t g_speed_pid_lateral_velocity_mm_s;
extern volatile int32_t g_speed_pid_sideslip_angle_mdeg;
extern volatile int32_t g_speed_pid_suggested_heading_mdeg;
extern volatile uint8_t g_speed_pid_sideslip_observation_active;
extern volatile uint8_t g_speed_pid_sideslip_control_enabled;
extern volatile int8_t g_speed_pid_sideslip_direction;
extern volatile uint32_t g_speed_pid_sideslip_consistent_ms;
#endif

bool MotorFourSpeedPid_Init(void);
void MotorFourSpeedPid_Task(void);
void MotorFourSpeedPid_EmergencyStop(void);
void MotorFourSpeedPid_LowVoltageStop(void);
#ifdef SPEED_PID_RDK_ACTIVE_VARIANT
void MotorFourSpeedPid_SetRdkLinkReady(bool ready);
void MotorFourSpeedPid_SetRdkCommand(int16_t linear_mm_s,
                                     int16_t angular_ddeg_s);
bool MotorFourSpeedPid_SetRdkDistanceCommand(uint16_t motion_id,
                                             uint16_t distance_mm,
                                             uint16_t maximum_speed_mm_s);
#endif

#endif
