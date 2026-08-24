#include <assert.h>
#include <stdio.h>

#include "motor_four_speed_pid.h"
#include "onboard_imu_test.h"
#include "tim.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
TIM_HandleTypeDef htim1 = {TIM1, 0U, 0U, 0U};
TIM_HandleTypeDef htim2 = {TIM2, 0U, 0U, 0U};
TIM_HandleTypeDef htim3 = {TIM3, 0U, 0U, 0U};
TIM_HandleTypeDef htim5 = {TIM5, 0U, 0U, 0U};
TIM_HandleTypeDef htim8 = {TIM8, 0U, 0U, 0U};
volatile OnboardImuTestState g_onboard_imu_test_state = ONBOARD_IMU_TEST_READY;
volatile int32_t g_onboard_imu_test_yaw_rate_mdps = 0L;
volatile int32_t g_onboard_imu_test_roll_rate_mdps = 0L;
volatile int32_t g_onboard_imu_test_yaw_mdeg = 0L;
volatile OnboardImuTestSample g_onboard_imu_test_sample = {0};

static uint32_t tick;
static GPIO_PinState start = GPIO_PIN_SET;

uint32_t HAL_GetTick(void) { return tick; }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  if ((port == KEY_START_GPIO_Port) && (pin == KEY_START_Pin)) return start;
  return GPIO_PIN_SET;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  if (state == GPIO_PIN_SET) port->IDR |= pin;
  else port->IDR &= (uint32_t)(~pin);
}
void MockHal_SetCompare(TIM_HandleTypeDef *timer, uint32_t channel,
                        uint32_t value)
{
  if (channel == TIM_CHANNEL_1) timer->compare_ch1 = value;
  if (channel == TIM_CHANNEL_4) timer->compare_ch4 = value;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{ (void)timer; (void)channel; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer,
                                       uint32_t channel)
{ (void)timer; (void)channel; return HAL_OK; }

static void Step(uint32_t ms)
{
  tick += ms;
  MotorFourSpeedPid_Task();
}

static void AssertPwmZero(void)
{
  assert(g_speed_pid_pwm[0] == 0U && g_speed_pid_pwm[1] == 0U);
  assert(g_speed_pid_pwm[2] == 0U && g_speed_pid_pwm[3] == 0U);
}

static void AdvanceForwardCounts(uint16_t counts)
{
  g_speed_pid_encoder[0] -= (int32_t)counts;
  htim8.counter = (uint16_t)(htim8.counter + counts);
  g_speed_pid_encoder[2] -= (int32_t)counts;
  htim1.counter = (uint16_t)(htim1.counter + counts);
}

static void AdvanceReverseCounts(uint16_t counts)
{
  g_speed_pid_encoder[0] += (int32_t)counts;
  htim8.counter = (uint16_t)(htim8.counter - counts);
  g_speed_pid_encoder[2] += (int32_t)counts;
  htim1.counter = (uint16_t)(htim1.counter - counts);
}

static void AdvanceForwardCountsUneven(uint16_t left_counts,
                                       uint16_t right_counts)
{
  g_speed_pid_encoder[0] -= (int32_t)left_counts;
  htim8.counter = (uint16_t)(htim8.counter + right_counts);
  g_speed_pid_encoder[2] -= (int32_t)left_counts;
  htim1.counter = (uint16_t)(htim1.counter + right_counts);
}

static void StartRdkRun(void)
{
  start = GPIO_PIN_SET;
  assert(MotorFourSpeedPid_Init());
  MotorFourSpeedPid_SetRdkLinkReady(false);
  MotorFourSpeedPid_Task();
  assert(g_speed_pid_state == SPEED_PID_WAITING_IMU);
  AssertPwmZero();
  MotorFourSpeedPid_SetRdkLinkReady(true);
  MotorFourSpeedPid_Task();
  assert(g_speed_pid_state == SPEED_PID_WAITING_START);
  Step(399U);
  assert(g_speed_pid_state == SPEED_PID_WAITING_START);
  AssertPwmZero();
  Step(1U);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  assert(g_speed_pid_pivot_phase == 340U);
  AssertPwmZero();
}

int main(void)
{
  tick = 0U;
  g_onboard_imu_test_sample.valid = true;
  g_onboard_imu_test_sample.accel_cal_norm_mg = 1000L;
  assert(MotorFourSpeedPid_Init());
  MotorFourSpeedPid_SetRdkLinkReady(false);
  MotorFourSpeedPid_Task();
  assert(g_speed_pid_state == SPEED_PID_WAITING_IMU);
  AssertPwmZero();

  /* 即使按PB3，没有认证链路也不得进入RUNNING。 */
  start = GPIO_PIN_RESET;
  MotorFourSpeedPid_Task();
  Step(SPEED_PID_DEBOUNCE_MS);
  assert(g_speed_pid_state == SPEED_PID_WAITING_IMU);
  AssertPwmZero();

  start = GPIO_PIN_SET;
  MotorFourSpeedPid_Task();
  MotorFourSpeedPid_SetRdkLinkReady(true);
  MotorFourSpeedPid_Task();
  assert(g_speed_pid_state == SPEED_PID_WAITING_START);
  AssertPwmZero();
  Step(399U);
  assert(g_speed_pid_state == SPEED_PID_WAITING_START);
  AssertPwmZero();
  Step(1U);
  assert(g_speed_pid_state == SPEED_PID_RUNNING);
  AssertPwmZero();

  /* 0 -> 100 mm/s必须是真正的S曲线：首周期只到0.12 counts/20 ms，
   * 随后速度增量先增大、再减小，约400 ms准确收敛到14.134 counts。 */
  StartRdkRun();
  MotorFourSpeedPid_SetRdkCommand(100, 0);
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_left_target_x100 == 12L);
  assert(g_speed_pid_right_target_x100 == 12L);
  assert(g_speed_pid_pwm[0] > 0U && g_speed_pid_pwm[1] > 0U);
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_left_target_x100 == 36L);
  for (unsigned int sample = 0U; sample < 18U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS);
  }
  assert(g_speed_pid_left_target_x100 == 1413L);
  assert(g_speed_pid_right_target_x100 == 1413L);

  /* 正常零速度命令走S曲线减速，不允许像安全故障那样单周期断PWM。
   * 中途制造一次0->100命令沿只用于刷新无编码器主机桩的堵转计时，
   * 不执行控制周期，因此不改变正在验证的减速轨迹。 */
  MotorFourSpeedPid_SetRdkCommand(0, 0);
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_left_target_x100 > 0L);
  assert(g_speed_pid_left_target_x100 < 1413L);
  MotorFourSpeedPid_SetRdkCommand(100, 0);
  MotorFourSpeedPid_SetRdkCommand(0, 0);
  for (unsigned int sample = 0U; sample < 19U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS);
  }
  assert(g_speed_pid_left_target_x100 == 0L);
  assert(g_speed_pid_right_target_x100 == 0L);
  AssertPwmZero();

  /* PB3/ESTOP类安全停车必须绕过S曲线，并清空曲线速度、加速度状态。 */
  MotorFourSpeedPid_SetRdkCommand(100, 0);
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_left_target_x100 == 12L);
  MotorFourSpeedPid_EmergencyStop();
  assert(g_speed_pid_state == SPEED_PID_ABORTED);
  AssertPwmZero();

  /* 重新初始化后的第一周期仍从同一个S曲线起点开始，证明无残留状态。 */
  StartRdkRun();
  MotorFourSpeedPid_SetRdkCommand(100, 0);
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_left_target_x100 == 12L);
  MotorFourSpeedPid_EmergencyStop();
  AssertPwmZero();

  /* 遥控快速倒车切前进转向：每次换向含200 ms断PWM，随后目标又沿
   * S曲线上升。800 ms窗口内每轮已有80计数，不能按窗口末尾的高目标
   * 倒推整段而误报堵转；按逐周期目标积分后应继续RUNNING。 */
  StartRdkRun();
  MotorFourSpeedPid_SetRdkCommand(-150, 0);
  for (unsigned int sample = 0U; sample < 35U; ++sample)
  {
    AdvanceReverseCounts(3U);
    Step(SPEED_PID_SAMPLE_MS);
    assert(g_speed_pid_state == SPEED_PID_RUNNING);
  }
  MotorFourSpeedPid_SetRdkCommand(200, -400);
  for (unsigned int sample = 0U; sample < 40U; ++sample)
  {
    AdvanceForwardCounts(2U);
    Step(SPEED_PID_SAMPLE_MS);
    assert(g_speed_pid_state == SPEED_PID_RUNNING);
  }
  MotorFourSpeedPid_EmergencyStop();
  AssertPwmZero();

  /* 正负角速度映射和+5 deg/s边界仍在独立短场景中验证。 */
  StartRdkRun();

  /* 协议规定逆时针为正。架空左弧命令应让左侧目标小于右侧，
   * 同时四轮仍保持前进目标，不允许变成原地旋转。 */
  MotorFourSpeedPid_SetRdkCommand(80, 10);
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_yaw_target_mdps == 1000L);
  /* S曲线刚起步且基础目标低于可靠6-count轮速时，先保持左右相等；
   * 基础目标超过机械下限后再建立差速。 */
  assert(g_speed_pid_left_target_x100 == g_speed_pid_right_target_x100);
  for (unsigned int sample = 0U; sample < 10U; ++sample)
  {
    AdvanceForwardCounts(3U);
    Step(SPEED_PID_SAMPLE_MS);
  }
  assert(g_speed_pid_left_target_x100 < g_speed_pid_right_target_x100);
  assert(g_speed_pid_left_target_x100 >= 0L);

  /* 顺时针负角速度是严格镜像：左侧目标应高于右侧。先经过一个
   * 1 deg/s限斜率周期回到0，再在第二个周期达到-1 deg/s。 */
  MotorFourSpeedPid_SetRdkCommand(80, -10);
  Step(SPEED_PID_SAMPLE_MS);
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_yaw_target_mdps == -1000L);
  assert(g_speed_pid_left_target_x100 > g_speed_pid_right_target_x100);
  assert(g_speed_pid_right_target_x100 >= 0L);

  /* 明显效果档使用STM32现有临时包络的边界100 mm/s、+5 deg/s。
   * 六个角速度限斜率周期后应准确达到+5000 mdps，仍保持非负轮速。 */
  MotorFourSpeedPid_SetRdkCommand(100, 50);
  for (unsigned int sample = 0U; sample < 6U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS);
  }
  assert(g_speed_pid_yaw_target_mdps == 5000L);
  assert(g_speed_pid_left_target_x100 < g_speed_pid_right_target_x100);
  assert(g_speed_pid_left_target_x100 >= 0L);

  /* Mode75手感满量级转向必须保持内轮至少6 counts/20 ms，不能在
   * 松开转向或减速期间把一侧压成0而诱发单轮堵转。 */
  MotorFourSpeedPid_SetRdkCommand(200, 400);
  for (unsigned int sample = 0U; sample < 40U; ++sample)
  {
    AdvanceForwardCounts(20U);
    Step(SPEED_PID_SAMPLE_MS);
  }
  assert(g_speed_pid_yaw_target_mdps == 40000L);
  assert(g_speed_pid_left_target_x100 >= 600L);
  assert(g_speed_pid_right_target_x100 > g_speed_pid_left_target_x100);
  MotorFourSpeedPid_SetRdkCommand(0, 0);
  AdvanceForwardCounts(20U);
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_left_target_x100 == g_speed_pid_right_target_x100);

  MotorFourSpeedPid_EmergencyStop();
  assert(g_speed_pid_state == SPEED_PID_ABORTED);
  AssertPwmZero();

  /* Mode72专用辨识上限为300 mm/s；301 mm/s必须被本模块
   * 再次拦截，不能只依赖UART帧解析层。 */
  StartRdkRun();
  MotorFourSpeedPid_SetRdkCommand(301, 0);
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_left_target_x100 == 0L);
  assert(g_speed_pid_right_target_x100 == 0L);
  AssertPwmZero();
  MotorFourSpeedPid_SetRdkCommand(300, 0);
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_left_target_x100 > 0L);
  assert(g_speed_pid_right_target_x100 > 0L);
  MotorFourSpeedPid_EmergencyStop();
  AssertPwmZero();

  /* 电脑遥控没有固定任务终点。持续合法命令超过旧190秒总截止仍应
   * RUNNING；失联仍由RDK V1的200/400 ms看门狗在链路模块中锁止。 */
  StartRdkRun();
  MotorFourSpeedPid_SetRdkCommand(100, 0);
  for (unsigned int sample = 0U; sample < 9505U; ++sample)
  {
    AdvanceForwardCounts(3U);
    Step(SPEED_PID_SAMPLE_MS);
    assert(g_speed_pid_state == SPEED_PID_RUNNING);
  }
  MotorFourSpeedPid_EmergencyStop();
  AssertPwmZero();

  /* IMU故障同样必须立即停车，不等待正常S曲线减速。 */
  StartRdkRun();
  MotorFourSpeedPid_SetRdkCommand(100, 0);
  for (unsigned int sample = 0U; sample < 5U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS);
  }
  assert(g_speed_pid_left_target_x100 > 0L);
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_I2C_ERROR;
  Step(1U);
  assert(g_speed_pid_state == SPEED_PID_IMU_FAULT);
  AssertPwmZero();
  g_onboard_imu_test_state = ONBOARD_IMU_TEST_READY;

  /* PB3后先保持1秒零命令，再从0升到80 mm/s。遥控版窗口必须从
   * 首次非零目标重新获得完整800 ms；完整800 ms仍无任何编码器进展
   * 仍属于真实堵转，必须锁止停车。 */
  StartRdkRun();

  for (unsigned int sample = 0U; sample < 50U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS);
    assert(g_speed_pid_state == SPEED_PID_RUNNING);
    AssertPwmZero();
  }

  MotorFourSpeedPid_SetRdkCommand(80, 0);
  for (unsigned int sample = 0U; sample < 39U; ++sample)
  {
    Step(SPEED_PID_SAMPLE_MS);
    assert(g_speed_pid_state == SPEED_PID_RUNNING);
  }
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_state == SPEED_PID_M1_STALL);
  AssertPwmZero();

  /* 4 m距离动作在STM32本地按编码器完成。同一motion_id重复帧只能
   * 刷新命令年龄，不能重置距离起点；到28268 counts后必须state=3。 */
  StartRdkRun();
  assert(MotorFourSpeedPid_SetRdkDistanceCommand(27U, 4000U, 300U));
  assert(g_speed_pid_pivot_phase == 341U);
  assert(g_speed_pid_distance_target_counts == 28268L);
  AdvanceForwardCounts(1000U);
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_distance_progress_counts == 1000L);
  assert(MotorFourSpeedPid_SetRdkDistanceCommand(27U, 4000U, 300U));
  AdvanceForwardCounts(1000U);
  Step(SPEED_PID_SAMPLE_MS);
  assert(g_speed_pid_distance_progress_counts == 2000L);
  assert(!MotorFourSpeedPid_SetRdkDistanceCommand(28U, 4000U, 300U));

  /* 处理后的IMU仍用于角速度阻尼，但不再单独决定低频航向方向。 */
  g_onboard_imu_test_yaw_rate_mdps = 3000L;
  for (unsigned int sample = 0U; sample < 20U; ++sample)
  {
    AdvanceForwardCounts(100U);
    Step(SPEED_PID_SAMPLE_MS);
  }
  assert(g_speed_pid_processed_yaw_mdeg > 250L);
  assert(g_speed_pid_yaw_target_mdps == 0L);
  assert(g_speed_pid_processed_yaw_control_enabled == 1U);
  g_onboard_imu_test_yaw_rate_mdps = 0L;

  /* 左轮累计更多对应物理右转；编码器航向应为负并命令正角速度左纠。 */
  for (unsigned int sample = 0U; sample < 5U; ++sample)
  {
    AdvanceForwardCountsUneven(110U, 90U);
    Step(SPEED_PID_SAMPLE_MS);
  }
  assert(g_speed_pid_angle_relative_mdeg < -150L);
  assert(g_speed_pid_yaw_target_mdps > 0L);
  assert(g_speed_pid_left_target_x100 < g_speed_pid_right_target_x100);
  while (g_speed_pid_state == SPEED_PID_RUNNING)
  {
    AdvanceForwardCounts(1000U);
    Step(SPEED_PID_SAMPLE_MS);
  }
  assert(g_speed_pid_state == SPEED_PID_COMPLETE);
  assert(g_speed_pid_distance_progress_counts >= 28268L);
  AssertPwmZero();

  puts("rdk active motor tests passed");
  return 0;
}
