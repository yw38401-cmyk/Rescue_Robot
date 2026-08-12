#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "motor_m3_single_test.h"
#include "motor_m3_telemetry.h"
#include "usart.h"

volatile MotorM3SingleState g_motor_m3_single_state;
volatile uint32_t g_motor_m3_single_elapsed_ms;
volatile int32_t g_motor_m3_single_encoder_total;
volatile int32_t g_motor_m3_single_run_delta;
volatile uint32_t g_motor_m3_single_invalid_transitions;

UART_HandleTypeDef huart4 = {UART4};

static uint32_t mock_tick;
static HAL_StatusTypeDef transmit_result = HAL_OK;
static unsigned int transmit_calls;
static char transmitted_line[160];

uint32_t HAL_GetTick(void)
{
  return mock_tick;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,
                                      uint8_t *data,
                                      uint16_t length)
{
  size_t copy_length = length;

  assert(uart == &huart4);
  assert(copy_length < sizeof(transmitted_line));
  memcpy(transmitted_line, data, copy_length);
  transmitted_line[copy_length] = '\0';
  transmit_calls++;
  return transmit_result;
}

static void ResetTelemetry(void)
{
  mock_tick = 0U;
  transmit_result = HAL_OK;
  transmit_calls = 0U;
  transmitted_line[0] = '\0';
  g_motor_m3_single_state = MOTOR_M3_SINGLE_WAITING_START;
  g_motor_m3_single_elapsed_ms = 0U;
  g_motor_m3_single_encoder_total = 0;
  g_motor_m3_single_run_delta = 0;
  g_motor_m3_single_invalid_transitions = 0U;
  MotorM3Telemetry_Init();
}

static void TestWaitingAndRunningLines(void)
{
  ResetTelemetry();

  MotorM3Telemetry_Task();
  assert(transmit_calls == 1U);
  assert(strstr(transmitted_line, "M3,tick=0,state=WAITING") != NULL);
  assert(strstr(transmitted_line,
                ",elapsed=0,pwm=0,enc=0,delta=0,invalid=0\r\n") != NULL);
  assert(g_motor_m3_telemetry_sent == 1U);

  MotorM3Telemetry_OnTxComplete(&huart4);
  mock_tick = 100U;
  g_motor_m3_single_state = MOTOR_M3_SINGLE_RUNNING;
  g_motor_m3_single_elapsed_ms = 70U;
  g_motor_m3_single_encoder_total = 123;
  g_motor_m3_single_run_delta = -45;
  g_motor_m3_single_invalid_transitions = 2U;
  MotorM3Telemetry_Task();

  assert(transmit_calls == 2U);
  assert(strstr(transmitted_line, "M3,tick=100,state=RUNNING") != NULL);
  assert(strstr(transmitted_line,
                ",elapsed=70,pwm=160,enc=123,delta=-45,invalid=2\r\n") != NULL);
}

static void TestBusyAndErrorRecovery(void)
{
  UART_HandleTypeDef other_uart = {(void *)5};

  ResetTelemetry();
  MotorM3Telemetry_Task();

  mock_tick = 100U;
  MotorM3Telemetry_Task();
  assert(transmit_calls == 1U);
  assert(g_motor_m3_telemetry_dropped == 1U);

  MotorM3Telemetry_OnTxComplete(&other_uart);
  mock_tick = 200U;
  MotorM3Telemetry_Task();
  assert(transmit_calls == 1U);
  assert(g_motor_m3_telemetry_dropped == 2U);

  MotorM3Telemetry_OnUartError(&huart4);
  transmit_result = HAL_ERROR;
  mock_tick = 300U;
  MotorM3Telemetry_Task();
  assert(transmit_calls == 2U);
  assert(g_motor_m3_telemetry_dropped == 4U);
}

int main(void)
{
  TestWaitingAndRunningLines();
  TestBusyAndErrorRecovery();
  puts("motor_m3_telemetry host tests passed");
  return 0;
}
