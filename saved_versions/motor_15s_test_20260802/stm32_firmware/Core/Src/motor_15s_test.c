#include "motor_15s_test.h"

#include "tim.h"

#define MOTOR_15S_TEST_DEBOUNCE_MS 30U

#if (MOTOR_15S_TEST_TARGET != MOTOR_15S_TEST_TARGET_M3) && \
    (MOTOR_15S_TEST_TARGET != MOTOR_15S_TEST_TARGET_M4) && \
    (MOTOR_15S_TEST_TARGET != MOTOR_15S_TEST_TARGET_BOTH)
#error "MOTOR_15S_TEST_TARGET must be M3, M4, or BOTH"
#endif

#if (MOTOR_15S_TEST_DIRECTION != 1) && (MOTOR_15S_TEST_DIRECTION != -1)
#error "MOTOR_15S_TEST_DIRECTION must be +1 or -1"
#endif

typedef struct
{
  GPIO_PinState sampled;
  GPIO_PinState stable;
  uint32_t changed_ms;
} StartButton;

volatile Motor15sTestState g_motor_15s_test_state = MOTOR_15S_TEST_WAITING;
volatile uint32_t g_motor_15s_test_elapsed_ms = 0U;

static StartButton start_button;
static uint32_t run_started_ms;

static void Motor15sTest_SetM3(int16_t pwm)
{
  uint16_t duty = 0U;

  if (pwm > 0)
  {
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
    duty = (uint16_t)pwm;
  }
  else if (pwm < 0)
  {
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_SET);
    duty = (uint16_t)(-pwm);
  }
  else
  {
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  }

  if (duty > MOTOR_15S_TEST_PWM_COUNTS)
  {
    duty = MOTOR_15S_TEST_PWM_COUNTS;
  }
  if (htim3.Instance == TIM3)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, duty);
  }
}

static void Motor15sTest_SetM4(int16_t pwm)
{
  uint16_t duty = 0U;

  if (pwm > 0)
  {
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
    duty = (uint16_t)pwm;
  }
  else if (pwm < 0)
  {
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);
    duty = (uint16_t)(-pwm);
  }
  else
  {
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
  }

  if (duty > MOTOR_15S_TEST_PWM_COUNTS)
  {
    duty = MOTOR_15S_TEST_PWM_COUNTS;
  }
  if (htim3.Instance == TIM3)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, duty);
  }
}

static void Motor15sTest_StopOutputs(void)
{
  Motor15sTest_SetM3(0);
  Motor15sTest_SetM4(0);
}

void Motor15sTest_EmergencyStop(void)
{
  Motor15sTest_StopOutputs();
  g_motor_15s_test_elapsed_ms = 0U;
  if (g_motor_15s_test_state != MOTOR_15S_TEST_FAULT)
  {
    g_motor_15s_test_state = MOTOR_15S_TEST_ABORTED;
  }
}

static bool Motor15sTest_StartPressedEdge(uint32_t now)
{
  GPIO_PinState sample = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);

  if (sample != start_button.sampled)
  {
    start_button.sampled = sample;
    start_button.changed_ms = now;
  }

  if ((start_button.stable != start_button.sampled) &&
      ((uint32_t)(now - start_button.changed_ms) >=
       MOTOR_15S_TEST_DEBOUNCE_MS))
  {
    start_button.stable = start_button.sampled;
    return start_button.stable == GPIO_PIN_RESET;
  }
  return false;
}

static bool Motor15sTest_SafetyButtonPressed(void)
{
  /* PB4/PB5 不等待消抖，任一路检测到低电平就立即锁止停车。 */
  return (HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin) == GPIO_PIN_RESET) ||
         (HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin) == GPIO_PIN_RESET);
}

static void Motor15sTest_Start(uint32_t now)
{
  const int16_t command =
      (int16_t)(MOTOR_15S_TEST_DIRECTION * (int16_t)MOTOR_15S_TEST_PWM_COUNTS);

  Motor15sTest_StopOutputs();
  run_started_ms = now;
  g_motor_15s_test_elapsed_ms = 0U;

#if (MOTOR_15S_TEST_TARGET == MOTOR_15S_TEST_TARGET_M3)
  Motor15sTest_SetM3(command);
#elif (MOTOR_15S_TEST_TARGET == MOTOR_15S_TEST_TARGET_M4)
  Motor15sTest_SetM4(command);
#else
  Motor15sTest_SetM3(command);
  Motor15sTest_SetM4(command);
#endif

  g_motor_15s_test_state = MOTOR_15S_TEST_RUNNING;
}

bool Motor15sTest_Init(void)
{
  uint32_t now = HAL_GetTick();

  g_motor_15s_test_state = MOTOR_15S_TEST_WAITING;
  g_motor_15s_test_elapsed_ms = 0U;
  Motor15sTest_StopOutputs();

  if (htim3.Instance != TIM3)
  {
    g_motor_15s_test_state = MOTOR_15S_TEST_FAULT;
    return false;
  }

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK)
  {
    g_motor_15s_test_state = MOTOR_15S_TEST_FAULT;
    Motor15sTest_StopOutputs();
    return false;
  }
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)
  {
    g_motor_15s_test_state = MOTOR_15S_TEST_FAULT;
    Motor15sTest_StopOutputs();
    return false;
  }

  start_button.sampled =
      HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  start_button.stable = start_button.sampled;
  start_button.changed_ms = now;
  return true;
}

void Motor15sTest_Task(void)
{
  uint32_t now = HAL_GetTick();
  bool start_edge = Motor15sTest_StartPressedEdge(now);

  if (Motor15sTest_SafetyButtonPressed())
  {
    Motor15sTest_EmergencyStop();
    return;
  }

  if (g_motor_15s_test_state == MOTOR_15S_TEST_RUNNING)
  {
    uint32_t elapsed = (uint32_t)(now - run_started_ms);
    g_motor_15s_test_elapsed_ms = elapsed;
    if (elapsed >= MOTOR_15S_TEST_RUN_TIME_MS)
    {
      /* 到时先撤销物理输出，再更新完成状态。 */
      Motor15sTest_StopOutputs();
      g_motor_15s_test_elapsed_ms = MOTOR_15S_TEST_RUN_TIME_MS;
      g_motor_15s_test_state = MOTOR_15S_TEST_COMPLETE;
    }
    return;
  }

  /* 每次上电只允许运行一次；完成、锁止或故障后必须复位。 */
  if ((g_motor_15s_test_state == MOTOR_15S_TEST_WAITING) && start_edge)
  {
    Motor15sTest_Start(now);
  }
}


