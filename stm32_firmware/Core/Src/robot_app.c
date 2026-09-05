/**
  ******************************************************************************
  * @file    robot_app.c
  * @brief   正式 STM32 应用调度、按钮消抖和底盘安全门控实现。
  *
  * 当前整改阶段的执行顺序：
  * 1. RobotApp_Init() 先把 PWM 和方向输出归零；
  * 2. 初始化三个低有效按钮的消抖状态；
  * 3. RobotApp_Task() 在主循环中非阻塞地更新按钮；
  * 4. robot_start_gate 模块执行阵营选择和启动规则；
  * 5. 底盘三环已经迁入，但UART4看门狗和低压保护完成前不发运动许可。
  *
  * 本文件不在中断中延时、打印日志或执行阻塞式串口收发。
  ******************************************************************************
  */

#include "robot_app.h"

#include "app_config.h"
#include "battery_monitor.h"
#include "box_servo_button_control.h"
#include "buzzer_test.h"
#include "chassis_calibration_65mm.h"
#include "chassis_controller.h"
#include "onboard_imu_test.h"
#include "rdk_v1_link.h"
#include "servo_controller.h"

#include <stddef.h>

#define ROBOT_APP_ODOMETRY_SAMPLE_MS 50U

/** 单个低有效按钮的非阻塞消抖状态。 */
typedef struct
{
  /** GPIO 端口和引脚来自 app_config.h 的已确认映射。 */
  GPIO_TypeDef *port;
  uint16_t pin;
  /** 最近一次直接采样值，可能仍包含机械抖动。 */
  GPIO_PinState sampled_state;
  /** 连续稳定达到消抖时间后才更新的可信状态。 */
  GPIO_PinState stable_state;
  /** sampled_state 最近一次变化的 HAL 毫秒节拍。 */
  uint32_t sample_changed_ms;
  /** 稳定状态刚从松开变为按下时，仅置位一个任务周期。 */
  bool pressed_edge;
} DebouncedButton;

/* 三个按钮分别维护状态，避免长按或抖动造成重复事件。 */
static DebouncedButton start_button;
static DebouncedButton red_button;
static DebouncedButton blue_button;

/* 启动规则状态由纯逻辑模块集中管理，便于单元测试。 */
static RobotStartGate start_gate;
static uint8_t selection_epoch;
static uint8_t start_epoch;
static bool remote_control_running;
static uint16_t odometry_sample_sequence;
static uint32_t last_odometry_sample_ms;
static BoxServoButtonControl box_servo_buttons;
/* 急停会把底盘状态改成ABORTED，因此必须先保存最初的底盘故障原因。 */
static ChassisState latched_chassis_fault_state;

static uint16_t ChassisFaultCode(ChassisState state);

static int16_t SpeedX100ToMmPerSecond(int32_t speed_x100,
                                     int8_t motion_direction)
{
  int64_t magnitude = speed_x100;
  int64_t speed_mm_s;

  if (magnitude < 0L) { magnitude = -magnitude; }
  /*
   * Mode128实测9956 counts=2000 mm，控制周期20 ms。
   * speed_x100的换算可约成 speed_x100*1000/9956，整数舍入避免漂移。
   */
  speed_mm_s = (magnitude * 1000LL + 4978LL) / 9956LL;
  if (speed_mm_s > 32767LL) { speed_mm_s = 32767LL; }
  if (motion_direction < 0) { speed_mm_s = -speed_mm_s; }
  if (motion_direction == 0) { speed_mm_s = 0LL; }
  return (int16_t)speed_mm_s;
}

static int16_t YawRateMdpsToDdegPerSecond(int32_t yaw_rate_mdps)
{
  int32_t rounded;
  if (yaw_rate_mdps >= 0L)
  {
    rounded = (yaw_rate_mdps + 50L) / 100L;
  }
  else
  {
    rounded = (yaw_rate_mdps - 50L) / 100L;
  }
  if (rounded > 32767L) { rounded = 32767L; }
  if (rounded < -32768L) { rounded = -32768L; }
  return (int16_t)rounded;
}

static void PublishOdometry(const ChassisStatus *chassis_status)
{
  RdkV1Odometry odometry;
  int32_t left_speed_x100;
  int32_t right_speed_x100;
  int8_t left_motion_direction;
  int8_t right_motion_direction;
  uint32_t now = HAL_GetTick();

  if (chassis_status == NULL) { return; }
  if ((uint32_t)(now - last_odometry_sample_ms) <
      ROBOT_APP_ODOMETRY_SAMPLE_MS)
  {
    return;
  }
  last_odometry_sample_ms = now;

  /*
   * 停车确认采用每侧前后轮中较大的速度幅值，不能用平均值掩盖
   * 单轮仍在转动。四轮顺序为M1左后、M2右后、M3左前、M4右前。
   */
  left_speed_x100 = chassis_status->speed_x100[0];
  if (left_speed_x100 < 0L) { left_speed_x100 = -left_speed_x100; }
  {
    int32_t m3_speed_x100 = chassis_status->speed_x100[2];
    if (m3_speed_x100 < 0L) { m3_speed_x100 = -m3_speed_x100; }
    if (m3_speed_x100 > left_speed_x100)
    {
      left_speed_x100 = m3_speed_x100;
    }
  }
  right_speed_x100 = chassis_status->speed_x100[1];
  if (right_speed_x100 < 0L) { right_speed_x100 = -right_speed_x100; }
  {
    int32_t m4_speed_x100 = chassis_status->speed_x100[3];
    if (m4_speed_x100 < 0L) { m4_speed_x100 = -m4_speed_x100; }
    if (m4_speed_x100 > right_speed_x100)
    {
      right_speed_x100 = m4_speed_x100;
    }
  }

  left_motion_direction = chassis_status->motion_direction;
  right_motion_direction = chassis_status->motion_direction;
  if (chassis_status->mode == CHASSIS_MODE_PIVOT)
  {
    /*
     * 原地差速没有统一的整车前进方向。左转时左侧倒车、右侧前进；
     * 右转完全镜像。不得继续把motion_direction=STOP换算成零轮速。
     */
    left_motion_direction = (chassis_status->pivot_direction > 0) ? -1 : 1;
    right_motion_direction = -left_motion_direction;
  }
  odometry.left_speed_mm_s = SpeedX100ToMmPerSecond(
      left_speed_x100, left_motion_direction);
  odometry.right_speed_mm_s = SpeedX100ToMmPerSecond(
      right_speed_x100, right_motion_direction);
  /*
   * ODOMETRY的车体角速度必须在停车时也持续反映当前板载IMU。
   * chassis_status中的中环滤波量只在底盘RUNNING时更新，动作结束后会冻结；
   * 若继续发送该残值，静止零偏和减速带冲击后的漂移测试都会得到假数据。
   */
  odometry.yaw_rate_ddeg_s = YawRateMdpsToDdegPerSecond(
      g_onboard_imu_test_yaw_rate_mdps);
  odometry.sample_sequence = ++odometry_sample_sequence;
  RdkV1Link_SetOdometry(&odometry);
}

static uint8_t NextEpoch(uint8_t value)
{
  ++value;
  return (value == 0U) ? 1U : value;
}

static uint16_t LinkFaultCode(RdkV1Fault fault)
{
  switch (fault)
  {
    case RDK_V1_FAULT_HEARTBEAT_TIMEOUT:
    case RDK_V1_FAULT_BOOT_CHANGED: return 0x0002U;
    case RDK_V1_FAULT_MOTION_TIMEOUT: return 0x0003U;
    case RDK_V1_FAULT_EMERGENCY_STOP: return 0x0004U;
    case RDK_V1_FAULT_UART:
    case RDK_V1_FAULT_RX_OVERFLOW: return 0x0005U;
    case RDK_V1_FAULT_ILLEGAL_MOTION: return 0x00F0U;
    default: return 0U;
  }
}

static uint8_t GetStmState(void)
{
  if (start_gate.faulted) { return 7U; }
  if (remote_control_running) { return 5U; }
  if (start_gate.start_latched) { return 5U; }
  if (start_gate.start_requested) { return 4U; }
  if (start_gate.alliance == ROBOT_ALLIANCE_NONE) { return 1U; }
  if (!start_gate.rdk_alliance_confirmed) { return 2U; }
  return 3U;
}

static void PublishLinkStatus(void)
{
  RdkV1LocalStatus status;
  ChassisStatus chassis_status;
  uint16_t flags = 0U;
  RdkV1Fault link_fault = RdkV1Link_GetFault();

  if (RdkV1Link_IsHeartbeatReady()) { flags |= (1U << 0); }
  if (start_gate.rdk_alliance_confirmed) { flags |= (1U << 1); }
  if (start_gate.start_latched || remote_control_running) { flags |= (1U << 2); }
  if (g_onboard_imu_test_state == ONBOARD_IMU_TEST_READY) { flags |= (1U << 4); }
  if (BatteryMonitor_IsSampleValid()) { flags |= (1U << 5); }

  status.stm_state = GetStmState();
  status.alliance = start_gate.alliance;
  status.status_flags = flags;
  status.fault_code = LinkFaultCode(link_fault);
  if (status.fault_code == 0U)
  {
    status.fault_code = ChassisFaultCode(latched_chassis_fault_state);
  }
  if (BatteryMonitor_GetState() == BATTERY_MONITOR_LOW_LATCHED)
  {
    status.fault_code = 0x0010U;
  }
  status.battery_mv = BatteryMonitor_GetBatteryMv();
  status.battery_adc_raw = BatteryMonitor_GetRawAdc();
  status.battery_state = (uint8_t)BatteryMonitor_GetState();
  status.battery_calibrated = BATTERY_MONITOR_CALIBRATED != 0U;
  ChassisController_GetStatus(&chassis_status);
  status.left_target_x100 = (int16_t)chassis_status.left_target_x100;
  status.right_target_x100 = (int16_t)chassis_status.right_target_x100;
  status.left_pwm = chassis_status.pwm[0];
  status.right_pwm = chassis_status.pwm[1];
  status.selection_epoch = selection_epoch;
  status.start_epoch = start_epoch;
  status.announce_team = !remote_control_running &&
      (start_gate.alliance != ROBOT_ALLIANCE_NONE) &&
      !start_gate.rdk_alliance_confirmed && !start_gate.faulted;
  status.announce_start = !remote_control_running && start_gate.start_requested &&
      !start_gate.start_latched && !start_gate.faulted;
  RdkV1Link_SetLocalStatus(&status);
}

/**
  * @brief 将 M1～M4 的 PWM 和八个方向引脚全部恢复为安全值。
  *
  * 先判断 TIM3 句柄是否已经初始化，保证 Error_Handler() 即使在外设
  * 初始化中途被调用，也不会通过空定时器句柄访问寄存器。
  */
static void MotorOutputs_Stop(void)
{
  if (APP_MOTOR_PWM_TIMER.Instance != NULL)
  {
    /* M3左前和M4右前的两个硬件PWM通道均清零。 */
    __HAL_TIM_SET_COMPARE(&APP_MOTOR_PWM_TIMER,
                          APP_MOTOR_M3_PWM_CHANNEL,
                          0U);
    __HAL_TIM_SET_COMPARE(&APP_MOTOR_PWM_TIMER,
                          APP_MOTOR_M4_PWM_CHANNEL,
                          0U);
  }

  if (APP_MOTOR_M1_PWM_TIMER.Instance != NULL)
  {
    __HAL_TIM_SET_COMPARE(&APP_MOTOR_M1_PWM_TIMER,
                          APP_MOTOR_M1_PWM_CHANNEL,
                          0U);
  }
  if (APP_MOTOR_M2_PWM_TIMER.Instance != NULL)
  {
    __HAL_TIM_SET_COMPARE(&APP_MOTOR_M2_PWM_TIMER,
                          APP_MOTOR_M2_PWM_CHANNEL,
                          0U);
  }

  /* 八个方向输入全部拉低，禁止任何电机遗留方向命令。 */
  HAL_GPIO_WritePin(APP_MOTOR_M1_IN1_GPIO_PORT,
                    APP_MOTOR_M1_IN1_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M1_IN2_GPIO_PORT,
                    APP_MOTOR_M1_IN2_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M2_IN1_GPIO_PORT,
                    APP_MOTOR_M2_IN1_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M2_IN2_GPIO_PORT,
                    APP_MOTOR_M2_IN2_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M3_IN1_GPIO_PORT,
                    APP_MOTOR_M3_IN1_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M3_IN2_GPIO_PORT,
                    APP_MOTOR_M3_IN2_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M4_IN1_GPIO_PORT,
                    APP_MOTOR_M4_IN1_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M4_IN2_GPIO_PORT,
                    APP_MOTOR_M4_IN2_PIN,
                    GPIO_PIN_RESET);
}

/**
  * @brief 用当前物理电平初始化一个按钮，不制造虚假的上电按下沿。
  */
static void Button_Init(DebouncedButton *button,
                        GPIO_TypeDef *port,
                        uint16_t pin,
                        uint32_t now)
{
  GPIO_PinState state = HAL_GPIO_ReadPin(port, pin);

  /* 采样态和稳定态从同一物理电平开始，上电按住不会直接触发启动。 */
  button->port = port;
  button->pin = pin;
  button->sampled_state = state;
  button->stable_state = state;
  button->sample_changed_ms = now;
  button->pressed_edge = false;
}

/**
  * @brief 使用 HAL_GetTick() 时间差完成一次非阻塞按钮消抖。
  *
  * 原始电平每次变化都会重新计时；只有连续稳定达到
  * APP_BUTTON_DEBOUNCE_MS，才更新 stable_state。
  */
static void Button_Update(DebouncedButton *button, uint32_t now)
{
  GPIO_PinState sample = HAL_GPIO_ReadPin(button->port, button->pin);

  /* 按下沿只对当前一次 RobotApp_Task() 有效。 */
  button->pressed_edge = false;

  if (sample != button->sampled_state)
  {
    /* 发现新电平后重新开始稳定计时，不在这里立即接受按键。 */
    button->sampled_state = sample;
    button->sample_changed_ms = now;
  }

  /* 无符号时间差可正确处理 HAL 毫秒计数器回绕。 */
  if ((button->stable_state != button->sampled_state) &&
      ((uint32_t)(now - button->sample_changed_ms) >=
       APP_BUTTON_DEBOUNCE_MS))
  {
    button->stable_state = button->sampled_state;
    /* 按下接地，所以只有稳定低电平产生按下沿。 */
    button->pressed_edge = (button->stable_state == GPIO_PIN_RESET);
  }
}

/** @return true 表示消抖后的按钮当前处于低电平按下状态。 */
static bool Button_IsPressed(const DebouncedButton *button)
{
  return button->stable_state == GPIO_PIN_RESET;
}

HAL_StatusTypeDef RobotApp_Init(void)
{
  uint32_t now = HAL_GetTick();

  /* 任何按钮和状态初始化之前先停车，保证初始化失败也不产生运动。 */
  MotorOutputs_Stop();

  /* 清除旧阵营、旧确认、启动锁存和故障标志。 */
  RobotStartGate_Init(&start_gate);
  selection_epoch = 0U;
  start_epoch = 0U;
  remote_control_running = false;
  latched_chassis_fault_state = CHASSIS_STATE_UNINITIALIZED;
  BoxServoButtonControl_Init(&box_servo_buttons);

  /* 读取三个按钮当前电平，初始化时不把“上电正按住”当作有效沿。 */
  Button_Init(&start_button,
              APP_KEY_START_GPIO_PORT,
              APP_KEY_START_PIN,
              now);
  Button_Init(&red_button,
              APP_KEY_RED_GPIO_PORT,
              APP_KEY_RED_PIN,
              now);
  Button_Init(&blue_button,
              APP_KEY_BLUE_GPIO_PORT,
              APP_KEY_BLUE_PIN,
              now);

  /* 只启动PWM/编码器硬件，比较值仍为0且运动许可默认为false。 */
  if (ChassisController_Init() != HAL_OK)
  {
    RobotStartGate_EnterFault(&start_gate);
    MotorOutputs_Stop();
    return HAL_ERROR;
  }
  if (BatteryMonitor_Init() != HAL_OK)
  {
    RobotStartGate_EnterFault(&start_gate);
    MotorOutputs_Stop();
    return HAL_ERROR;
  }
  if (ServoController_Init() != HAL_OK)
  {
    RobotStartGate_EnterFault(&start_gate);
    MotorOutputs_Stop();
    return HAL_ERROR;
  }
  if (!RdkV1Link_Init())
  {
    RobotStartGate_EnterFault(&start_gate);
    MotorOutputs_Stop();
    return HAL_ERROR;
  }
  PublishLinkStatus();
  return HAL_OK;
}

void RobotApp_Task(void)
{
  uint32_t now = HAL_GetTick();
  bool red_pressed;
  bool blue_pressed;
  RobotAlliance previous_alliance;
  bool previous_start_requested;
  bool startup_ready;
  bool remote_control_ready;
  bool imu_ready;
  bool motion_permit;
  RdkV1MotionCommand command;
  RdkV1ActuatorCommand actuator_command;
  ChassisStatus chassis_status;
  bool chassis_parked;
  bool box_disable_chord;
  BoxServoButtonAction box_button_action;

  /* 每轮主循环只做快速 GPIO 采样和时间判断，不阻塞主循环。 */
  Button_Update(&start_button, now);
  Button_Update(&red_button, now);
  Button_Update(&blue_button, now);

  BatteryMonitor_Task();
  if (BatteryMonitor_GetState() == BATTERY_MONITOR_LOW_LATCHED)
  {
    /* 上电即运行的本地低压保护：不等待RDK、选队或启动按键。 */
    BuzzerTest_LatchContinuousAlarm();
  }
  RdkV1Link_Task();

  /* 规则层只接收消抖后的稳定电平和单周期按下沿。 */
  red_pressed = Button_IsPressed(&red_button);
  blue_pressed = Button_IsPressed(&blue_button);

  imu_ready = (g_onboard_imu_test_state == ONBOARD_IMU_TEST_READY) &&
      g_onboard_imu_test_sample.valid &&
      ((uint32_t)(now - g_onboard_imu_test_sample.sample_tick_ms) <=
       CHASSIS65_IMU_MAX_SAMPLE_AGE_MS);
  startup_ready = RdkV1Link_IsHeartbeatReady() &&
      BatteryMonitor_IsMotionSafe() &&
      imu_ready;
  remote_control_ready = RdkV1Link_IsRemoteControlReady();

  /*
   * 电脑遥控由网关remote模式心跳直接选择，不存在第二层人工许可，
   * 也不读取三个实体按钮。
   * 普通/自主模式仍完整执行阵营选择、PB3和两阶段RDK确认。
   */
  if (!remote_control_ready)
  {
    previous_alliance = start_gate.alliance;
    RobotStartGate_UpdateAlliance(&start_gate,
                                  red_pressed,
                                  blue_pressed,
                                  red_button.pressed_edge,
                                  blue_button.pressed_edge);
    if (start_gate.alliance != previous_alliance)
    {
      selection_epoch = NextEpoch(selection_epoch);
      start_epoch = 0U;
    }

    RobotStartGate_SetRdkConfirmation(
        &start_gate,
        start_gate.alliance,
        RdkV1Link_IsTeamConfirmed(start_gate.alliance, selection_epoch));
    previous_start_requested = start_gate.start_requested;
    if (startup_ready)
    {
      RobotStartGate_TryStart(&start_gate,
                              start_button.pressed_edge,
                              red_pressed,
                              blue_pressed);
    }
    if (!previous_start_requested && start_gate.start_requested)
    {
      start_epoch = NextEpoch(start_epoch);
    }
    RobotStartGate_SetRdkStartAcknowledgement(
        &start_gate,
        start_gate.alliance,
        RdkV1Link_IsStartAcknowledged(start_gate.alliance, start_epoch));
  }
  remote_control_running = remote_control_ready && startup_ready &&
      !start_gate.faulted;

  if ((RdkV1Link_GetFault() != RDK_V1_FAULT_NONE) ||
      (BatteryMonitor_GetState() == BATTERY_MONITOR_LOW_LATCHED) ||
      (BatteryMonitor_GetState() == BATTERY_MONITOR_ADC_FAULT) ||
      (start_gate.start_latched && !imu_ready))
  {
    RobotApp_EmergencyStop();
  }

  motion_permit = (remote_control_running || start_gate.start_latched) &&
      startup_ready && !start_gate.faulted;
  RdkV1Link_SetMotionArmed(motion_permit);
  ChassisController_SetSafetyPermit(motion_permit);
  if (motion_permit && RdkV1Link_GetMotionCommand(&command))
  {
    if (command.kind == RDK_V1_MOTION_VELOCITY)
    {
      (void)ChassisController_SetVelocityCommand(command.linear_mm_s,
                                                  command.angular_ddeg_s);
    }
    else if (command.kind == RDK_V1_MOTION_DISTANCE)
    {
      (void)ChassisController_StartDistance((int32_t)command.distance_mm,
                                             command.maximum_speed_mm_s,
                                             90000U);
    }
    else if (command.kind == RDK_V1_MOTION_PIVOT)
    {
      (void)ChassisController_SetPivotCommand(
          command.pivot_direction,
          command.pivot_wheel_speed_mm_s);
    }
  }
  ChassisController_Task();
  ChassisController_GetStatus(&chassis_status);
  chassis_parked =
      (chassis_status.pwm[0] == 0U) &&
      (chassis_status.pwm[1] == 0U) &&
      (chassis_status.pwm[2] == 0U) &&
      (chassis_status.pwm[3] == 0U) &&
      (chassis_status.left_target_x100 == 0) &&
      (chassis_status.right_target_x100 == 0);
  PublishOdometry(&chassis_status);
  if ((chassis_status.state >= CHASSIS_STATE_M1_STALL) &&
      (chassis_status.state != CHASSIS_STATE_COMPLETE))
  {
    if (latched_chassis_fault_state == CHASSIS_STATE_UNINITIALIZED)
    {
      latched_chassis_fault_state = chassis_status.state;
    }
    RobotApp_EmergencyStop();
  }

  if (!motion_permit)
  {
    ServoController_DisableAll();
  }
  while (RdkV1Link_GetActuatorCommand(&actuator_command))
  {
    if (actuator_command.control_mode == SERVO_CONTROL_DISABLE)
    {
      (void)ServoController_SetCommand(actuator_command.actuator_id,
                                       actuator_command.control_mode,
                                       0,
                                       0U);
    }
    else if (motion_permit)
    {
      (void)ServoController_SetCommand(
          actuator_command.actuator_id,
          actuator_command.control_mode,
          actuator_command.target_ddeg,
          actuator_command.maximum_rate_ddeg_s);
    }
  }

  /*
   * 已认证的remote/gamepad模式下复用实体按钮调试PC0方框舵机：
   * PB3回135度并启用，PB4增加5度，PB5减少5度，PB4+PB5关闭。
   * 双键使用原始低电平检测以缩短关闭延迟；普通自主模式按键含义不变。
   */
  box_disable_chord =
      (HAL_GPIO_ReadPin(APP_KEY_RED_GPIO_PORT,
                        APP_KEY_RED_PIN) == GPIO_PIN_RESET) &&
      (HAL_GPIO_ReadPin(APP_KEY_BLUE_GPIO_PORT,
                        APP_KEY_BLUE_PIN) == GPIO_PIN_RESET);
  BoxServoButtonControl_Update(&box_servo_buttons,
                               remote_control_running && motion_permit,
                               chassis_parked,
                               start_button.pressed_edge,
                               red_button.pressed_edge,
                               blue_button.pressed_edge,
                               box_disable_chord,
                               &box_button_action);
  if (box_button_action.type == BOX_SERVO_BUTTON_ACTION_SET_ANGLE)
  {
    (void)ServoController_SetCommand(
        SERVO_ACTUATOR_BOX,
        SERVO_CONTROL_ANGLE,
        box_button_action.target_ddeg,
        box_button_action.maximum_rate_ddeg_s);
  }
  else if (box_button_action.type == BOX_SERVO_BUTTON_ACTION_DISABLE)
  {
    (void)ServoController_SetCommand(SERVO_ACTUATOR_BOX,
                                     SERVO_CONTROL_DISABLE,
                                     0,
                                     0U);
  }
  ServoController_Task();
  PublishLinkStatus();
}

/*
 * 底盘控制器的状态枚举不能直接冒充协议故障码。这里把会触发整车急停的
 * 原始底盘原因映射到独立区间，并在急停覆盖底盘状态之前锁存。这样RDK
 * 能区分M1～M4堵转、IMU失效和动作超时，不再只看到笼统的state=7。
 */
static uint16_t ChassisFaultCode(ChassisState state)
{
  switch (state)
  {
    case CHASSIS_STATE_M1_STALL: return 0x0020U;
    case CHASSIS_STATE_M2_STALL: return 0x0021U;
    case CHASSIS_STATE_M3_STALL: return 0x0022U;
    case CHASSIS_STATE_M4_STALL: return 0x0023U;
    case CHASSIS_STATE_IMU_FAULT: return 0x0030U;
    case CHASSIS_STATE_INIT_FAULT: return 0x00F0U;
    case CHASSIS_STATE_MOTION_TIMEOUT: return 0x0003U;
    case CHASSIS_STATE_TURN_AUTHORITY_FAULT: return 0x0031U;
    default: return 0U;
  }
}

void RobotApp_EmergencyStop(void)
{
  /* 先锁死规则状态，再清除物理输出，防止后续任务重新启动车辆。 */
  remote_control_running = false;
  RobotStartGate_EnterFault(&start_gate);
  ChassisController_EmergencyStop();
  ServoController_EmergencyStop();
  MotorOutputs_Stop();
}

void RobotApp_SetRdkAllianceConfirmation(RobotAlliance alliance, bool confirmed)
{
  /* 协议层只提交已经完成帧校验和语义检查的结果。 */
  RobotStartGate_SetRdkConfirmation(&start_gate, alliance, confirmed);
}

void RobotApp_SetRdkStartAcknowledgement(RobotAlliance alliance,
                                         bool acknowledged)
{
  RobotStartGate_SetRdkStartAcknowledgement(&start_gate,
                                            alliance,
                                            acknowledged);
}

RobotAlliance RobotApp_GetAlliance(void)
{
  /* 只读查询，不修改启动门控。 */
  return start_gate.alliance;
}

bool RobotApp_IsStartLatched(void)
{
  /* 只表示启动条件已被接受，不表示当前阶段已经开放电机输出。 */
  return start_gate.start_latched;
}

bool RobotApp_IsFaulted(void)
{
  /* 故障状态只能通过系统安全复位重新初始化。 */
  return start_gate.faulted;
}
