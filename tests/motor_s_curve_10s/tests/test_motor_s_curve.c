#include <assert.h>
#include <stdio.h>

#include "motor_s_curve_test.h"
#include "tim.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
TIM_HandleTypeDef htim1 = {TIM1, 0U, 0U, 0U};
TIM_HandleTypeDef htim2 = {TIM2, 999U, 0U, 0U};
TIM_HandleTypeDef htim3 = {TIM3, 999U, 999U, 0U};
TIM_HandleTypeDef htim5 = {TIM5, 999U, 0U, 0U};
TIM_HandleTypeDef htim8 = {TIM8, 0U, 0U, 0U};

static uint32_t tick;
static GPIO_PinState start = GPIO_PIN_SET;
static GPIO_PinState red = GPIO_PIN_SET;
static GPIO_PinState blue = GPIO_PIN_SET;
static unsigned int pwm_starts;
static unsigned int encoder_starts;

uint32_t HAL_GetTick(void)
{
  return tick;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  if ((port == KEY_START_GPIO_Port) && (pin == KEY_START_Pin)) return start;
  if ((port == KEY_RED_GPIO_Port) && (pin == KEY_RED_Pin)) return red;
  if ((port == KEY_BLUE_GPIO_Port) && (pin == KEY_BLUE_Pin)) return blue;
  return GPIO_PIN_SET;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  (void)port;
  (void)pin;
  (void)state;
}

void MockHal_SetCompare(TIM_HandleTypeDef *timer,
                        uint32_t channel,
                        uint32_t value)
{
  if (channel == TIM_CHANNEL_1) timer->compare_ch1 = value;
  else if (channel == TIM_CHANNEL_4) timer->compare_ch4 = value;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
  (void)timer;
  (void)channel;
  pwm_starts++;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer,
                                        uint32_t channel)
{
  (void)timer;
  assert(channel == TIM_CHANNEL_ALL);
  encoder_starts++;
  return HAL_OK;
}

static void Step(uint32_t ms, int16_t d1, int16_t d2, int16_t d3, int16_t d4)
{
  tick += ms;
  g_motor_s_curve_encoder[0] += d1;
  htim8.counter = (uint16_t)(htim8.counter + d2);
  g_motor_s_curve_encoder[2] += d3;
  htim1.counter = (uint16_t)(htim1.counter + d4);
  MotorSCurve_Task();
}

static void PressStart(void)
{
  start = GPIO_PIN_RESET;
  MotorSCurve_Task();
  Step(MOTOR_S_CURVE_DEBOUNCE_MS, 0, 0, 0, 0);
}

static void AssertPwm(uint16_t left, uint16_t right)
{
  assert(htim5.compare_ch1 == left);  /* M1左后 */
  assert(htim3.compare_ch1 == left);  /* M3左前 */
  assert(htim2.compare_ch1 == right); /* M2右后 */
  assert(htim3.compare_ch4 == right); /* M4右前 */
  assert(g_motor_s_curve_left_pwm == left);
  assert(g_motor_s_curve_right_pwm == right);
}

static void AssertStopped(void)
{
  AssertPwm(0U, 0U);
}

static void Reset(void)
{
  tick = 0U;
  start = GPIO_PIN_SET;
  red = GPIO_PIN_SET;
  blue = GPIO_PIN_SET;
  htim1.counter = 0U;
  htim8.counter = 0U;
  htim5.compare_ch1 = 999U;
  htim2.compare_ch1 = 999U;
  htim3.compare_ch1 = 999U;
  htim3.compare_ch4 = 999U;
  pwm_starts = 0U;
  encoder_starts = 0U;
}

static void TestCompleteSequence(void)
{
  Reset();
  assert(MotorSCurve_Init());
  AssertStopped();
  assert(pwm_starts == 4U);
  assert(encoder_starts == 2U);

  PressStart();
  assert(g_motor_s_curve_state == MOTOR_S_CURVE_RUNNING);
  assert(g_motor_s_curve_phase == MOTOR_S_CURVE_PHASE_RAMP);
  AssertPwm(0U, 0U);

  Step(250U, -50, 50, -50, 50);
  AssertPwm(140U, 140U);
  Step(250U, -50, 50, -50, 50);
  assert(g_motor_s_curve_phase == MOTOR_S_CURVE_PHASE_STRAIGHT);
  AssertPwm(280U, 280U);

  Step(500U, -100, 100, -100, 100);
  assert(g_motor_s_curve_phase == MOTOR_S_CURVE_PHASE_LEFT);
  AssertPwm(0U, 420U);

  /* 左侧主动停车超过600 ms，不得误报M1/M3堵转。 */
  Step(2250U, 0, 1600, 0, 1600);
  assert(g_motor_s_curve_phase == MOTOR_S_CURVE_PHASE_RIGHT);
  AssertPwm(420U, 0U);

  /* 右侧主动停车超过600 ms，不得误报M2/M4堵转。 */
  Step(2250U, -1600, 0, -1600, 0);
  assert(g_motor_s_curve_phase == MOTOR_S_CURVE_PHASE_LEFT);
  AssertPwm(0U, 420U);

  Step(2250U, 0, 1600, 0, 1600);
  assert(g_motor_s_curve_phase == MOTOR_S_CURVE_PHASE_RIGHT);
  AssertPwm(420U, 0U);

  Step(2250U, -1600, 0, -1600, 0);
  assert(g_motor_s_curve_state == MOTOR_S_CURVE_COMPLETE);
  assert(g_motor_s_curve_elapsed_ms == MOTOR_S_CURVE_RUN_TIME_MS);
  assert(g_motor_s_curve_phase == MOTOR_S_CURVE_PHASE_STOPPED);
  AssertStopped();
}

static void TestM3StallStopsAll(void)
{
  Reset();
  assert(MotorSCurve_Init());
  PressStart();
  /* 先运行一次任务，让斜坡产生非零PWM并启动运动反馈计时。 */
  Step(2U, 0, 1, 0, 1);
  Step(MOTOR_S_CURVE_STALL_TIME_MS, -100, 100, 0, 100);
  assert(g_motor_s_curve_state == MOTOR_S_CURVE_M3_STALL);
  AssertStopped();
}

static void TestSafetyButtonStopsAll(void)
{
  Reset();
  assert(MotorSCurve_Init());
  PressStart();
  Step(300U, -100, 100, -100, 100);
  red = GPIO_PIN_RESET;
  MotorSCurve_Task();
  assert(g_motor_s_curve_state == MOTOR_S_CURVE_ABORTED);
  AssertStopped();
}

static void TestSecondStartPressStopsAll(void)
{
  Reset();
  assert(MotorSCurve_Init());
  PressStart();

  /* 先释放PB3并完成消抖，再产生第二次有效按下沿。 */
  start = GPIO_PIN_SET;
  MotorSCurve_Task();
  Step(MOTOR_S_CURVE_DEBOUNCE_MS, -20, 20, -20, 20);
  start = GPIO_PIN_RESET;
  MotorSCurve_Task();
  Step(MOTOR_S_CURVE_DEBOUNCE_MS, -20, 20, -20, 20);

  assert(g_motor_s_curve_state == MOTOR_S_CURVE_ABORTED);
  AssertStopped();
}

int main(void)
{
  TestCompleteSequence();
  TestM3StallStopsAll();
  TestSafetyButtonStopsAll();
  TestSecondStartPressStopsAll();
  puts("motor_s_curve_10s host tests passed");
  return 0;
}
