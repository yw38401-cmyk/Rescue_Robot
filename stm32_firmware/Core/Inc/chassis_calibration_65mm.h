#ifndef CHASSIS_CALIBRATION_65MM_H
#define CHASSIS_CALIBRATION_65MM_H

/*
 * 65 mm天然橡胶轮正式底盘标定（2026-08-26冻结）。
 * 四轮顺序固定为：M1左后、M2右后、M3左前、M4右前。
 * 这里只放已经由实车数据支持的执行层参数；电池阈值、舵机限位和
 * 视觉横向位置等尚未标定项目不得在这里猜测。
 */

#define CHASSIS65_WHEEL_DIAMETER_MM              65U
#define CHASSIS65_TIRE_WIDTH_MM                  26U
#define CHASSIS65_VEHICLE_HEIGHT_MM             195U
#define CHASSIS65_GROUND_CLEARANCE_MM             30U
#define CHASSIS65_FRONT_OUTER_WIDTH_MM           188U
#define CHASSIS65_REAR_OUTER_WIDTH_MM            188U

/* Mode128以9956 counts完成2 m；使用整数比例避免浮点换算累计漂移。 */
#define CHASSIS65_COUNTS_PER_2000MM             9956L
#define CHASSIS65_COUNTS_PER_MM                  4.978f

#define CHASSIS65_CONTROL_PERIOD_MS                20U
#define CHASSIS65_IMU_MAX_SAMPLE_AGE_MS             60U
#define CHASSIS65_DIRECTION_SETTLE_MS             800U
#define CHASSIS65_STALL_WINDOW_MS                 600U
#define CHASSIS65_STALL_MIN_PROGRESS_PERCENT       10U
#define CHASSIS65_STALL_MIN_PROGRESS_COUNTS        20L
/* 电脑遥控允许人工短暂停顿和地面瞬时打滑，但完全堵转仍须自动停车。 */
#define CHASSIS65_REMOTE_STALL_WINDOW_MS          1200U
#define CHASSIS65_REMOTE_STALL_MIN_PROGRESS_PERCENT  2U
#define CHASSIS65_REMOTE_STALL_MIN_PROGRESS_COUNTS   6L

/*
 * 混合测速器参数：
 * - nominal_sample_ms：速度输出统一换算到20 ms控制周期；
 * - maximum_window_ms：低速累计窗口最多100 ms；
 * - zero_timeout_ms：连续200 ms无脉冲后确认速度为零；
 * - low_speed_count_threshold：单周期少于3 counts时启用累计窗口；
 * - filter_alpha：1.0表示不再额外低通，避免叠加相位延迟。
 */
#define CHASSIS65_SPEED_EST_NOMINAL_SAMPLE_MS       20U
#define CHASSIS65_SPEED_EST_MAXIMUM_WINDOW_MS       100U
#define CHASSIS65_SPEED_EST_ZERO_TIMEOUT_MS          200U
#define CHASSIS65_SPEED_EST_LOW_COUNT_THRESHOLD        3L
#define CHASSIS65_SPEED_EST_FILTER_ALPHA               1.0f

#define CHASSIS65_SPEED_KP                         2.0f
#define CHASSIS65_SPEED_KI                         4.0f
#define CHASSIS65_SPEED_KD                         0.0f
#define CHASSIS65_SPEED_INTEGRAL_LIMIT           100.0f
#define CHASSIS65_SPEED_CORRECTION_LIMIT         110.0f

#define CHASSIS65_MIN_RELIABLE_SPEED_COUNTS        6.0f
#define CHASSIS65_NORMAL_SPEED_COUNTS              30.0f
#define CHASSIS65_POSITION_SPEED_COUNTS            80.0f
#define CHASSIS65_NORMAL_PWM_LIMIT                275U
#define CHASSIS65_OBSTACLE_PWM                    320U
#define CHASSIS65_IMPACT_PWM_LIMIT               1049U
/* 直行高速语义目标；约3000 mm/s时前馈进入PWM1049饱和区。 */
#define CHASSIS65_REMOTE_FORWARD_MAX_MM_S         3000U
#define CHASSIS65_REMOTE_REVERSE_MAX_MM_S          800U
#define CHASSIS65_REMOTE_NORMAL_MAX_MM_S           300U
#define CHASSIS65_DISTANCE_MAX_MM_S                 900U

#define CHASSIS65_SCURVE_MAX_ACCELERATION          60.0f
#define CHASSIS65_SCURVE_MAX_JERK                 300.0f
#define CHASSIS65_DISTANCE_ACCELERATION_MS         400U
#define CHASSIS65_DISTANCE_SLOWDOWN_COUNTS        4000L

/* 2 m直线实车冻结：前进+1.03度；倒车+2.50度，末3000 counts回正。 */
#define CHASSIS65_FORWARD_HEADING_MDEG            1030L
#define CHASSIS65_REVERSE_HEADING_MDEG            2500L
#define CHASSIS65_REVERSE_HEADING_RETURN_COUNTS   3000L
#define CHASSIS65_HEADING_TOLERANCE_MDEG           250L
#define CHASSIS65_HEADING_KP                        2.0f
#define CHASSIS65_HEADING_MAX_RATE_MDPS            8000L
#define CHASSIS65_YAW_RATE_KP                       2.0f
#define CHASSIS65_YAW_RATE_KI                       1.0f
#define CHASSIS65_YAW_RATE_INTEGRAL_LIMIT           3.0f
#define CHASSIS65_YAW_RATE_INTEGRAL_ZONE_DPS        2.0f
#define CHASSIS65_YAW_RATE_MAX_DIFF_COUNTS         25.0f
#define CHASSIS65_YAW_FILTER_ALPHA                  0.2f

/* 65 mm轮四轮同向滚动90度转向：Mode116/117/118/119实车基线。 */
#define CHASSIS65_TURN_TARGET_MDEG                90000L
#define CHASSIS65_TURN_TOLERANCE_MDEG              1000L
#define CHASSIS65_TURN_MAX_RATE_MDPS               60000L
#define CHASSIS65_TURN_OUTER_SPEED_COUNTS           66.0f
#define CHASSIS65_TURN_OUTER_MIN_SPEED_COUNTS       20.0f
#define CHASSIS65_TURN_OUTER_MAX_SPEED_COUNTS       80.0f
#define CHASSIS65_TURN_INNER_SPEED_COUNTS            6.0f
#define CHASSIS65_TURN_INNER_RATIO                    0.075f
#define CHASSIS65_TURN_ANCHOR_COMMAND_RATIO           (6.0f / 66.0f)
#define CHASSIS65_TURN_LEFT_ANCHOR_RADIUS_CM          42.255f
#define CHASSIS65_TURN_LEFT_EFFECTIVE_TRACK_CM        33.769344f
#define CHASSIS65_TURN_LEFT_ACTUAL_RATIO               0.42899f
#define CHASSIS65_TURN_RIGHT_ANCHOR_RADIUS_CM         42.085f
#define CHASSIS65_TURN_RIGHT_EFFECTIVE_TRACK_CM       31.721943f
#define CHASSIS65_TURN_RIGHT_ACTUAL_RATIO              0.45256f
/* Mode120～122倒车组合实测：半径cm -> 命令内/外轮比。 */
#define CHASSIS65_REVERSE_RADIUS_1_CM                  40.125f
#define CHASSIS65_REVERSE_RATIO_1                      (6.0f / 66.0f)
#define CHASSIS65_REVERSE_RADIUS_2_CM                  57.750f
#define CHASSIS65_REVERSE_RATIO_2                       0.322f
#define CHASSIS65_REVERSE_RADIUS_3_CM                  85.800f
#define CHASSIS65_REVERSE_RATIO_3                       0.460f
#define CHASSIS65_TURN_YAW_FF_PER_DPS                0.70f
#define CHASSIS65_TURN_YAW_RATE_KP                    0.4f
#define CHASSIS65_TURN_YAW_RATE_KI                    0.2f
#define CHASSIS65_TURN_YAW_INTEGRAL_LIMIT             5.0f
#define CHASSIS65_TURN_YAW_INTEGRAL_ZONE_DPS          5.0f
#define CHASSIS65_TURN_YAW_MAX_DIFF_COUNTS           80.0f
#define CHASSIS65_TURN_CORRECTION_LIMIT              220.0f
#define CHASSIS65_TURN_PWM_LIMIT                    1049U
#define CHASSIS65_TURN_TIMEOUT_MS                   5000U

/* PWM = kS + kV * |target counts/20 ms|，来自65 mm轮落地辨识。 */
#define CHASSIS65_M1_FORWARD_KS                43.321503f
#define CHASSIS65_M1_FORWARD_KV                 3.428097f
#define CHASSIS65_M2_FORWARD_KS                42.958888f
#define CHASSIS65_M2_FORWARD_KV                 3.434582f
#define CHASSIS65_M3_FORWARD_KS                43.423110f
#define CHASSIS65_M3_FORWARD_KV                 3.397521f
#define CHASSIS65_M4_FORWARD_KS                42.182547f
#define CHASSIS65_M4_FORWARD_KV                 3.464390f

#define CHASSIS65_M1_REVERSE_KS                38.864689f
#define CHASSIS65_M1_REVERSE_KV                 3.717316f
#define CHASSIS65_M2_REVERSE_KS                37.637842f
#define CHASSIS65_M2_REVERSE_KV                 3.777248f
#define CHASSIS65_M3_REVERSE_KS                38.969149f
#define CHASSIS65_M3_REVERSE_KV                 3.703838f
#define CHASSIS65_M4_REVERSE_KS                38.448976f
#define CHASSIS65_M4_REVERSE_KV                 3.724163f

#endif /* CHASSIS_CALIBRATION_65MM_H */
