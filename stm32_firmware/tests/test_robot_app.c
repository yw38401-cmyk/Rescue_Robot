/*
 * robot_app.c 的电脑端 HAL 替身集成测试。
 * 模拟毫秒节拍、按钮 GPIO、TIM3 比较值、M1/M2安全PWM GPIO和四电机
 * 方向输出，验证应用初始化、消抖、启动锁存和故障处理始终安全停车。
 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "main.h"
#include "battery_monitor.h"
#include "onboard_imu_test.h"
#include "rdk_v1_link.h"
#include "robot_app.h"
#include "servo_controller.h"
#include "tim.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
uint32_t mock_tim1_instance;
uint32_t mock_tim2_instance;
uint32_t mock_tim3_instance;
uint32_t mock_tim5_instance;
uint32_t mock_tim8_instance;
TIM_HandleTypeDef htim1 = {TIM1, 0U, 0U, 0U};
TIM_HandleTypeDef htim2 = {TIM2, 789U, 0U, 0U};
TIM_HandleTypeDef htim3 = {TIM3, 123U, 456U, 0U};
TIM_HandleTypeDef htim5 = {TIM5, 987U, 0U, 0U};
TIM_HandleTypeDef htim8 = {TIM8, 0U, 0U, 0U};

volatile OnboardImuTestState g_onboard_imu_test_state =
    ONBOARD_IMU_TEST_READY;
volatile int32_t g_onboard_imu_test_yaw_rate_mdps;
volatile int32_t g_onboard_imu_test_yaw_mdeg;
volatile OnboardImuTestSample g_onboard_imu_test_sample = {.valid = true};
uint32_t mock_primask;

static uint32_t mock_tick;
/* 三个按钮空闲为高电平，按下时测试代码把对应状态改为低电平。 */
static GPIO_PinState start_state = GPIO_PIN_SET;
static GPIO_PinState red_state = GPIO_PIN_SET;
static GPIO_PinState blue_state = GPIO_PIN_SET;
static unsigned int unsafe_direction_write_count;
static unsigned int safe_output_low_write_count;
static bool mock_remote_control;
static bool mock_motion_armed;
static BatteryMonitorState mock_battery_state = BATTERY_MONITOR_READY;
static unsigned int continuous_alarm_latch_count;
static unsigned int servo_command_count;
static uint8_t last_servo_actuator_id;
static uint8_t last_servo_control_mode;
static int16_t last_servo_target_ddeg;
static uint16_t last_servo_rate_ddeg_s;
static RdkV1Odometry last_odometry;
static unsigned int odometry_publish_count;
static bool mock_motion_command_pending;
static RdkV1MotionCommand mock_motion_command;

HAL_StatusTypeDef BatteryMonitor_Init(void) { return HAL_OK; }
void BatteryMonitor_Task(void) {}
bool BatteryMonitor_IsMotionSafe(void)
{
  return mock_battery_state == BATTERY_MONITOR_READY;
}
bool BatteryMonitor_IsSampleValid(void) { return true; }
uint16_t BatteryMonitor_GetBatteryMv(void) { return 12000U; }
uint16_t BatteryMonitor_GetRawAdc(void) { return 0U; }
BatteryMonitorState BatteryMonitor_GetState(void)
{
  return mock_battery_state;
}
void BuzzerTest_LatchContinuousAlarm(void)
{
  continuous_alarm_latch_count++;
}

bool RdkV1Link_Init(void) { return true; }
void RdkV1Link_Task(void) {}
void RdkV1Link_SetMotionArmed(bool armed) { mock_motion_armed = armed; }
void RdkV1Link_SetLocalStatus(const RdkV1LocalStatus *status) { (void)status; }
void RdkV1Link_SetOdometry(const RdkV1Odometry *odometry)
{
  last_odometry = *odometry;
  odometry_publish_count++;
}
bool RdkV1Link_IsHeartbeatReady(void) { return true; }
bool RdkV1Link_IsRemoteControlReady(void) { return mock_remote_control; }
bool RdkV1Link_IsTeamConfirmed(RobotAlliance alliance, uint8_t epoch)
{
  return (alliance != ROBOT_ALLIANCE_NONE) && (epoch != 0U);
}
bool RdkV1Link_IsStartAcknowledged(RobotAlliance alliance, uint8_t epoch)
{
  return (alliance != ROBOT_ALLIANCE_NONE) && (epoch != 0U);
}
bool RdkV1Link_GetMotionCommand(RdkV1MotionCommand *command)
{
  if (!mock_motion_command_pending)
  {
    return false;
  }
  *command = mock_motion_command;
  mock_motion_command_pending = false;
  return true;
}
RdkV1Fault RdkV1Link_GetFault(void) { return RDK_V1_FAULT_NONE; }
uint16_t RdkV1Link_GetRdkBootId(void) { return 1U; }
bool RdkV1Link_GetActuatorCommand(RdkV1ActuatorCommand *command)
{
  (void)command;
  return false;
}
HAL_StatusTypeDef ServoController_Init(void) { return HAL_OK; }
void ServoController_Task(void) {}
bool ServoController_SetCommand(uint8_t actuator_id, uint8_t control_mode,
                                int16_t target_ddeg,
                                uint16_t maximum_rate_ddeg_s)
{
  servo_command_count++;
  last_servo_actuator_id = actuator_id;
  last_servo_control_mode = control_mode;
  last_servo_target_ddeg = target_ddeg;
  last_servo_rate_ddeg_s = maximum_rate_ddeg_s;
  return true;
}
void ServoController_DisableAll(void) {}
void ServoController_EmergencyStop(void) {}

uint32_t HAL_GetTick(void)
{
  /* 用可控变量代替真实 SysTick，使测试可以精确推进消抖时间。 */
  return mock_tick;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  if ((port == KEY_START_GPIO_Port) && (pin == KEY_START_Pin))
  {
    return start_state;
  }
  if ((port == KEY_RED_GPIO_Port) && (pin == KEY_RED_Pin))
  {
    return red_state;
  }
  if ((port == KEY_BLUE_GPIO_Port) && (pin == KEY_BLUE_Pin))
  {
    return blue_state;
  }
  return GPIO_PIN_SET;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port,
                       uint16_t pin,
                       GPIO_PinState state)
{
  (void)port;
  (void)pin;
  /* 安全阶段不允许任何 PWM GPIO 或方向引脚被写成高电平。 */
  if (state != GPIO_PIN_RESET)
  {
    unsafe_direction_write_count++;
  }
  else
  {
    safe_output_low_write_count++;
  }
}

void MockHal_SetCompare(TIM_HandleTypeDef *timer,
                        uint32_t channel,
                        uint32_t value)
{
  /* 记录 robot_app 写入的两路 PWM 比较值，供 assert 检查。 */
  if (channel == TIM_CHANNEL_1)
  {
    timer->compare_ch1 = value;
  }
  else if (channel == TIM_CHANNEL_4)
  {
    timer->compare_ch4 = value;
  }
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer,
                                    uint32_t channel)
{
  (void)timer;
  (void)channel;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer,
                                        uint32_t channel)
{
  (void)timer;
  (void)channel;
  return HAL_OK;
}

static void AdvanceAndTask(uint32_t milliseconds)
{
  mock_tick += milliseconds;
  g_onboard_imu_test_sample.sample_tick_ms = mock_tick;
  RobotApp_Task();
}

static void PressAndDebounce(GPIO_PinState *button_state)
{
  /* 先制造原始按下，再越过 30 ms 消抖时间触发稳定按下沿。 */
  *button_state = GPIO_PIN_RESET;
  RobotApp_Task();
  AdvanceAndTask(31U);
}

static void ReleaseAndDebounce(GPIO_PinState *button_state)
{
  *button_state = GPIO_PIN_SET;
  RobotApp_Task();
  AdvanceAndTask(31U);
}

int main(void)
{
  /* 初始化必须先清零四驱全部输出，且不得写出任何高电平命令。 */
  assert(RobotApp_Init() == HAL_OK);
  assert(htim3.compare_ch1 == 0U);
  assert(htim3.compare_ch4 == 0U);
  assert(htim2.compare_ch1 == 0U);
  assert(htim5.compare_ch1 == 0U);
  assert(unsafe_direction_write_count == 0U);
  /* 两个M1/M2 PWM GPIO加八个方向GPIO，初始化至少各清零一次。 */
  assert(safe_output_low_write_count >= 8U);
  assert(RobotApp_GetAlliance() == ROBOT_ALLIANCE_NONE);
  assert(!RobotApp_IsStartLatched());

  PressAndDebounce(&red_state);
  assert(RobotApp_GetAlliance() == ROBOT_ALLIANCE_RED);
  RobotApp_SetRdkAllianceConfirmation(ROBOT_ALLIANCE_RED, true);

  PressAndDebounce(&start_state);
  assert(RobotApp_IsStartLatched());
  assert(htim3.compare_ch1 == 0U);
  assert(htim3.compare_ch4 == 0U);

  blue_state = GPIO_PIN_RESET;
  AdvanceAndTask(31U);
  assert(RobotApp_GetAlliance() == ROBOT_ALLIANCE_RED);

  RobotApp_EmergencyStop();
  assert(RobotApp_IsFaulted());
  assert(!RobotApp_IsStartLatched());
  assert(htim3.compare_ch1 == 0U);
  assert(htim3.compare_ch4 == 0U);
  assert(htim2.compare_ch1 == 0U);
  assert(htim5.compare_ch1 == 0U);

  /* 已认证remote模式无需PB3/PB4/PB5即可取得许可；比赛锁存仍为false。 */
  start_state = GPIO_PIN_SET;
  red_state = GPIO_PIN_SET;
  blue_state = GPIO_PIN_SET;
  mock_remote_control = true;
  assert(RobotApp_Init() == HAL_OK);
  AdvanceAndTask(1U);
  assert(mock_motion_armed);
  assert(RobotApp_GetAlliance() == ROBOT_ALLIANCE_NONE);
  assert(!RobotApp_IsStartLatched());

  /* 停车时ODOMETRY仍必须发布当前IMU角速度，不能保留运动中环残值。 */
  g_onboard_imu_test_yaw_rate_mdps = 1234L;
  AdvanceAndTask(50U);
  assert(odometry_publish_count > 0U);
  assert(last_odometry.left_speed_mm_s == 0);
  assert(last_odometry.right_speed_mm_s == 0);
  assert(last_odometry.yaw_rate_ddeg_s == 12);

  /*
   * 右转差速时整车motion_direction为STOP，但右侧实际倒转轮速必须带负号
   * 发布，不能像旧实现一样把差速运行误报为左右轮速都为0。
   */
  mock_motion_command.kind = RDK_V1_MOTION_PIVOT;
  mock_motion_command.pivot_direction = -1;
  mock_motion_command.pivot_wheel_speed_mm_s = 800U;
  mock_motion_command_pending = true;
  AdvanceAndTask(1U);
  htim8.counter = 65516U;
  htim1.counter = 65516U;
  AdvanceAndTask(50U);
  assert(last_odometry.left_speed_mm_s == 0);
  assert(last_odometry.right_speed_mm_s < 0);

  mock_motion_command.kind = RDK_V1_MOTION_VELOCITY;
  mock_motion_command.linear_mm_s = 0;
  mock_motion_command.angular_ddeg_s = 0;
  mock_motion_command_pending = true;
  AdvanceAndTask(1U);

  /* remote/gamepad停车时，三个实体按钮只控制PC0方框舵机。 */
  PressAndDebounce(&start_state);
  assert(last_servo_actuator_id == SERVO_ACTUATOR_BOX);
  assert(last_servo_control_mode == SERVO_CONTROL_ANGLE);
  assert(last_servo_target_ddeg == 1350);
  assert(last_servo_rate_ddeg_s == 100U);
  ReleaseAndDebounce(&start_state);

  PressAndDebounce(&red_state);
  assert(last_servo_actuator_id == SERVO_ACTUATOR_BOX);
  assert(last_servo_control_mode == SERVO_CONTROL_ANGLE);
  assert(last_servo_target_ddeg == 1400);
  ReleaseAndDebounce(&red_state);

  PressAndDebounce(&blue_state);
  assert(last_servo_actuator_id == SERVO_ACTUATOR_BOX);
  assert(last_servo_control_mode == SERVO_CONTROL_ANGLE);
  assert(last_servo_target_ddeg == 1350);
  ReleaseAndDebounce(&blue_state);

  /* PB4+PB5原始低电平组合不等消抖，当前循环就关闭方框输出。 */
  red_state = GPIO_PIN_RESET;
  blue_state = GPIO_PIN_RESET;
  RobotApp_Task();
  assert(last_servo_actuator_id == SERVO_ACTUATOR_BOX);
  assert(last_servo_control_mode == SERVO_CONTROL_DISABLE);
  assert(servo_command_count >= 4U);
  red_state = GPIO_PIN_SET;
  blue_state = GPIO_PIN_SET;
  AdvanceAndTask(31U);

  /* 不依赖RDK模式或按钮：低压锁存一出现就长鸣并停车。 */
  mock_battery_state = BATTERY_MONITOR_LOW_LATCHED;
  AdvanceAndTask(1U);
  assert(continuous_alarm_latch_count > 0U);
  assert(RobotApp_IsFaulted());
  assert(!mock_motion_armed);
  assert(htim3.compare_ch1 == 0U);
  assert(htim3.compare_ch4 == 0U);

  puts("robot_app host tests passed");
  return 0;
}
  /* 红方选择、RDK 同阵营确认和启动按下依次满足后锁存启动。 */
  /* 即使已经锁存启动，当前阶段仍必须保持四驱全部输出为零。 */
  /* 启动后再按蓝方不能改变已经锁定的红方阵营。 */
  /* 故障处理必须撤销启动并再次保证所有底盘输出为零。 */
