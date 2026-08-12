#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "motor_pid_tuning.h"
#include "motor_pid_remote.h"
#include "pb3_buzzer.h"
#include "pid_controller.h"
#include "tim.h"
#include "usart.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
TIM_HandleTypeDef htim1 = {TIM1, 0U, 0U, 0U};
TIM_HandleTypeDef htim3 = {TIM3, 999U, 999U, 0U};
UART_HandleTypeDef huart4 = {UART4};

static uint32_t mock_tick;
static GPIO_PinState start_state = GPIO_PIN_SET;
static GPIO_PinState red_state = GPIO_PIN_SET;
static GPIO_PinState blue_state = GPIO_PIN_SET;
static GPIO_PinState m3_in1_state = GPIO_PIN_RESET;
static GPIO_PinState m3_in2_state = GPIO_PIN_RESET;
static GPIO_PinState m4_in1_state = GPIO_PIN_RESET;
static GPIO_PinState m4_in2_state = GPIO_PIN_RESET;
static GPIO_PinState buzzer_state = GPIO_PIN_RESET;
static unsigned int pwm_start_calls;
static unsigned int encoder_start_calls;
static uint8_t *uart_rx_destination;
static char uart_last_text[600];

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);

uint32_t HAL_GetTick(void)
{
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
  if ((port == M3_IN1_GPIO_Port) && (pin == M3_IN1_Pin))
  {
    m3_in1_state = state;
  }
  else if ((port == M3_IN2_GPIO_Port) && (pin == M3_IN2_Pin))
  {
    m3_in2_state = state;
  }
  else if ((port == M4_IN1_GPIO_Port) && (pin == M4_IN1_Pin))
  {
    m4_in1_state = state;
  }
  else if ((port == M4_IN2_GPIO_Port) && (pin == M4_IN2_Pin))
  {
    m4_in2_state = state;
  }
  else if ((port == BUZZER_GPIO_Port) && (pin == BUZZER_Pin))
  {
    buzzer_state = state;
  }
}

void MockHal_SetCompare(TIM_HandleTypeDef *timer,
                        uint32_t channel,
                        uint32_t value)
{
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
  pwm_start_calls++;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer,
                                        uint32_t channel)
{
  (void)timer;
  (void)channel;
  encoder_start_calls++;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart,
                                      uint8_t *data,
                                      uint16_t length)
{
  assert(uart == &huart4);
  assert(length == 1U);
  uart_rx_destination = data;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,
                                       uint8_t *data,
                                       uint16_t length)
{
  assert(uart == &huart4);
  assert(length < sizeof(uart_last_text));
  (void)snprintf(uart_last_text, sizeof(uart_last_text),
                 "%.*s", (int)length, (const char *)data);
  MotorPidRemote_OnTxComplete(uart);
  return HAL_OK;
}

static void AssertStopped(void)
{
  assert(htim3.compare_ch1 == 0U);
  assert(htim3.compare_ch4 == 0U);
  assert(m3_in1_state == GPIO_PIN_RESET);
  assert(m3_in2_state == GPIO_PIN_RESET);
  assert(m4_in1_state == GPIO_PIN_RESET);
  assert(m4_in2_state == GPIO_PIN_RESET);
}

static void SetM3AbState(uint8_t state)
{
  mock_gpio_c.IDR &= ~(uint32_t)(ENC3_A_Pin | ENC3_B_Pin);
  if ((state & 2U) != 0U)
  {
    mock_gpio_c.IDR |= ENC3_A_Pin;
  }
  if ((state & 1U) != 0U)
  {
    mock_gpio_c.IDR |= ENC3_B_Pin;
  }
  HAL_GPIO_EXTI_Callback(((state & 2U) != 0U) ?
                        ENC3_A_Pin : ENC3_B_Pin);
}

static void AddM3ForwardCounts(unsigned int counts)
{
  static const uint8_t sequence[4] = {2U, 3U, 1U, 0U};
  unsigned int index;

  for (index = 0U; index < counts; index++)
  {
    SetM3AbState(sequence[index % 4U]);
  }
}

static void AddM4ForwardCounts(unsigned int counts)
{
  htim1.counter = (uint16_t)(htim1.counter - counts);
}

static void TaskAfter(uint32_t milliseconds,
                      unsigned int m3_counts,
                      unsigned int m4_counts)
{
  AddM3ForwardCounts(m3_counts);
  AddM4ForwardCounts(m4_counts);
  mock_tick += milliseconds;
  MotorPidTuning_Task();
}

static void PressStart(void)
{
  start_state = GPIO_PIN_RESET;
  MotorPidTuning_Task();
  TaskAfter(31U, 0U, 0U);
}

static void ResetMocks(void)
{
  mock_tick = 0U;
  start_state = GPIO_PIN_SET;
  red_state = GPIO_PIN_SET;
  blue_state = GPIO_PIN_SET;
  m3_in1_state = GPIO_PIN_RESET;
  m3_in2_state = GPIO_PIN_RESET;
  m4_in1_state = GPIO_PIN_RESET;
  m4_in2_state = GPIO_PIN_RESET;
  buzzer_state = GPIO_PIN_RESET;
  mock_gpio_c.IDR = 0U;
  htim1.counter = 0U;
  htim3.compare_ch1 = 999U;
  htim3.compare_ch4 = 999U;
  pwm_start_calls = 0U;
  encoder_start_calls = 0U;
  uart_rx_destination = NULL;
  uart_last_text[0] = '\0';
}

static void WriteInt16Le(uint8_t *destination, int16_t value)
{
  uint16_t raw = (uint16_t)value;
  destination[0] = (uint8_t)(raw & 0xFFU);
  destination[1] = (uint8_t)(raw >> 8);
}

static void WriteUint32Le(uint8_t *destination, uint32_t value)
{
  destination[0] = (uint8_t)(value & 0xFFU);
  destination[1] = (uint8_t)((value >> 8) & 0xFFU);
  destination[2] = (uint8_t)((value >> 16) & 0xFFU);
  destination[3] = (uint8_t)((value >> 24) & 0xFFU);
}

static void BuildRemoteFrame(uint8_t *frame,
                             uint8_t sequence,
                             uint8_t command,
                             const uint8_t *payload)
{
  uint16_t crc;
  unsigned int index;

  frame[0] = 0xA5U;
  frame[1] = 0x5AU;
  frame[2] = MOTOR_PID_REMOTE_VERSION;
  frame[3] = sequence;
  frame[4] = command;
  frame[5] = 8U;
  for (index = 0U; index < 8U; index++)
  {
    frame[6U + index] = payload[index];
  }
  crc = MotorPidRemote_Crc16(frame, 14U);
  frame[14] = (uint8_t)(crc & 0xFFU);
  frame[15] = (uint8_t)(crc >> 8);
}

static void FeedRemoteFrame(const uint8_t *frame)
{
  unsigned int index;

  for (index = 0U; index < MOTOR_PID_REMOTE_FRAME_SIZE; index++)
  {
    assert(uart_rx_destination != NULL);
    *uart_rx_destination = frame[index];
    MotorPidRemote_OnRxComplete(&huart4);
  }
  MotorPidRemote_Task();
}

static void TestPidMathAndLimits(void)
{
  PidController controller;
  float output;

  PidController_Init(&controller, 2.0f, 1.0f, 0.0f,
                     -1.0f, 1.0f, -5.0f, 5.0f);
  output = PidController_Update(&controller, 4.0f, 4.0f, 0.01f);
  assert(output == 0.0f);
  output = PidController_Update(&controller, 4.0f, 0.0f, 0.01f);
  assert(output == 5.0f);
  assert(controller.integral == 0.0f);
  PidController_Reset(&controller);
  assert(controller.integral == 0.0f);
  assert(!controller.has_previous_error);
}

static void TestBalancedSpeedAndTimeout(void)
{
  unsigned int sample;

  ResetMocks();
  assert(MotorPidTuning_Init());
  assert(pwm_start_calls == 2U);
  assert(encoder_start_calls == 1U);
  AssertStopped();

  PressStart();
  assert(g_motor_pid_state == MOTOR_PID_RUNNING);
  assert(htim3.compare_ch1 == 160U);
  assert(htim3.compare_ch4 == 160U);
  assert(m3_in1_state == GPIO_PIN_RESET);
  assert(m3_in2_state == GPIO_PIN_SET);
  assert(m4_in1_state == GPIO_PIN_SET);
  assert(m4_in2_state == GPIO_PIN_RESET);

  for (sample = 0U; sample < 500U; sample++)
  {
    TaskAfter(10U, 4U, 4U);
  }
  assert(g_motor_pid_state == MOTOR_PID_COMPLETE);
  assert(g_motor_pid_elapsed_ms == MOTOR_PID_RUN_TIME_MS);
  assert(g_motor_pid_sample_count == 500U);
  AssertStopped();
}

static void TestIndependentCorrections(void)
{
  ResetMocks();
  assert(MotorPidTuning_Init());
  PressStart();
  TaskAfter(10U, 0U, 8U);
  assert(g_motor_pid_m3_pwm > 160U);
  assert(g_motor_pid_m4_pwm < 160U);
  assert(g_motor_pid_m3_pwm <= MOTOR_PID_MAX_PWM_COUNTS);
  assert(g_motor_pid_m4_pwm <= MOTOR_PID_MAX_PWM_COUNTS);
}

static void TestStallAndSafetyStop(void)
{
  unsigned int sample;

  ResetMocks();
  assert(MotorPidTuning_Init());
  PressStart();
  TaskAfter(MOTOR_PID_STALL_TIMEOUT_MS, 0U, 0U);
  assert(g_motor_pid_state == MOTOR_PID_STALL_FAULT);
  AssertStopped();

  /* 每100 ms仅一个毛刺计数，旧逻辑会不断刷新计时而绕过堵转。 */
  ResetMocks();
  assert(MotorPidTuning_Init());
  PressStart();
  for (sample = 0U; sample < 5U; sample++)
  {
    TaskAfter(100U, 1U, 1U);
  }
  assert(g_motor_pid_state == MOTOR_PID_STALL_FAULT);
  AssertStopped();

  /* 500 ms内达到目标计数10%的低速进展不能被误判为堵转。 */
  ResetMocks();
  assert(MotorPidTuning_Init());
  PressStart();
  for (sample = 0U; sample < 5U; sample++)
  {
    TaskAfter(100U, 4U, 4U);
  }
  assert(g_motor_pid_state == MOTOR_PID_RUNNING);

  ResetMocks();
  assert(MotorPidTuning_Init());
  PressStart();
  red_state = GPIO_PIN_RESET;
  MotorPidTuning_Task();
  assert(g_motor_pid_state == MOTOR_PID_ABORTED);
  AssertStopped();
}

static void TestPb3Buzzer(void)
{
  ResetMocks();
  Pb3Buzzer_Init();
  assert(buzzer_state == GPIO_PIN_RESET);

  start_state = GPIO_PIN_RESET;
  Pb3Buzzer_Task();
  mock_tick += PB3_BUZZER_DEBOUNCE_MS;
  Pb3Buzzer_Task();
  assert(buzzer_state == GPIO_PIN_SET);
  assert(g_pb3_buzzer_active);
  assert(g_pb3_buzzer_press_count == 1U);

  mock_tick += PB3_BUZZER_ON_TIME_MS;
  Pb3Buzzer_Task();
  assert(buzzer_state == GPIO_PIN_RESET);
  assert(!g_pb3_buzzer_active);
}

static void TestRemoteParametersStartStopAndTelemetry(void)
{
  uint8_t frame[MOTOR_PID_REMOTE_FRAME_SIZE];
  uint8_t payload[8] = {0U};

  ResetMocks();
  assert(MotorPidTuning_Init());
  Pb3Buzzer_Init();
  assert(MotorPidRemote_Init());
  MotorPidRemote_Task();
  assert(strstr(uart_last_text, "PID state=0") != NULL);
  assert(strstr(uart_last_text, "key_start=0") != NULL);
  assert(strstr(uart_last_text, "m3_target_x100=400") != NULL);
  assert(strstr(uart_last_text, "m4_target_x100=400") != NULL);

  WriteInt16Le(&payload[0], 700);
  WriteInt16Le(&payload[2], 50);
  WriteInt16Le(&payload[4], 0);
  BuildRemoteFrame(frame, 1U, MOTOR_PID_REMOTE_CMD_SET_GAINS, payload);
  FeedRemoteFrame(frame);
  assert(g_motor_pid_remote_last_result == MOTOR_PID_REMOTE_RESULT_OK);
  assert(g_motor_pid_kp == 7.0f);
  assert(g_motor_pid_ki == 0.5f);

  memset(payload, 0, sizeof(payload));
  WriteInt16Le(&payload[0], 450);
  WriteInt16Le(&payload[2], 170);
  BuildRemoteFrame(frame, 2U, MOTOR_PID_REMOTE_CMD_SET_TARGET, payload);
  FeedRemoteFrame(frame);
  assert(g_motor_pid_target == 4.5f);
  assert(g_motor_pid_m3_target == 4.5f);
  assert(g_motor_pid_m4_target == 4.5f);
  assert(g_motor_pid_feedforward_pwm == 170.0f);

  WriteInt16Le(&payload[4], 440);
  WriteInt16Le(&payload[6], 360);
  BuildRemoteFrame(frame, 9U, MOTOR_PID_REMOTE_CMD_SET_TARGET, payload);
  FeedRemoteFrame(frame);
  assert(g_motor_pid_remote_last_result == MOTOR_PID_REMOTE_RESULT_OK);
  assert(g_motor_pid_target == 4.0f);
  assert(g_motor_pid_m3_target == 4.4f);
  assert(g_motor_pid_m4_target == 3.6f);

  memset(payload, 0, sizeof(payload));
  WriteUint32Le(payload, MOTOR_PID_REMOTE_MAGIC);
  BuildRemoteFrame(frame, 3U, MOTOR_PID_REMOTE_CMD_START, payload);
  FeedRemoteFrame(frame);
  assert(g_motor_pid_remote_last_result ==
         MOTOR_PID_REMOTE_RESULT_NOT_ARMED);
  AssertStopped();

  BuildRemoteFrame(frame, 4U, MOTOR_PID_REMOTE_CMD_ARM, payload);
  FeedRemoteFrame(frame);
  assert(g_motor_pid_remote_armed);
  BuildRemoteFrame(frame, 5U, MOTOR_PID_REMOTE_CMD_START, payload);
  FeedRemoteFrame(frame);
  assert(g_motor_pid_state == MOTOR_PID_RUNNING);
  assert(!g_motor_pid_remote_armed);
  assert(htim3.compare_ch1 == 170U);
  assert(htim3.compare_ch4 == 170U);

  memset(payload, 0, sizeof(payload));
  BuildRemoteFrame(frame, 6U, MOTOR_PID_REMOTE_CMD_STOP, payload);
  FeedRemoteFrame(frame);
  assert(g_motor_pid_remote_last_result == MOTOR_PID_REMOTE_RESULT_OK);
  assert(g_motor_pid_state == MOTOR_PID_ABORTED);
  AssertStopped();

  frame[14] ^= 0x01U;
  FeedRemoteFrame(frame);
  assert(g_motor_pid_remote_invalid_frames == 1U);
}

int main(void)
{
  TestPidMathAndLimits();
  TestBalancedSpeedAndTimeout();
  TestIndependentCorrections();
  TestStallAndSafetyStop();
  TestPb3Buzzer();
  TestRemoteParametersStartStopAndTelemetry();
  puts("motor_m3_m4_pid_tuning host tests passed");
  return 0;
}
