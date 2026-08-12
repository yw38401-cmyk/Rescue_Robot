#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "motor_m1_m2_independent_test.h"
#include "motor_m1_m2_telemetry.h"
#include "usart.h"

volatile MotorPairState g_motor_pair_state;
volatile uint32_t g_motor_pair_elapsed_ms;
volatile int32_t g_motor_pair_m1_encoder;
volatile int32_t g_motor_pair_m1_delta;
volatile uint32_t g_motor_pair_m1_invalid;
volatile int32_t g_motor_pair_m2_encoder;
volatile int32_t g_motor_pair_m2_delta;
UART_HandleTypeDef huart4 = {UART4};
static uint32_t mock_tick;
static char line[192];

uint32_t HAL_GetTick(void) { return mock_tick; }
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,
                                      uint8_t *data,
                                      uint16_t length)
{
  assert(uart == &huart4);
  assert(length < sizeof(line));
  memcpy(line, data, length);
  line[length] = '\0';
  return HAL_OK;
}

int main(void)
{
  g_motor_pair_state = MOTOR_PAIR_RUNNING;
  g_motor_pair_elapsed_ms = 70U;
  g_motor_pair_m1_encoder = -123;
  g_motor_pair_m1_delta = -100;
  g_motor_pair_m1_invalid = 0U;
  g_motor_pair_m2_encoder = 150;
  g_motor_pair_m2_delta = 120;
  MotorPairTelemetry_Init();
  MotorPairTelemetry_Task();
  assert(strstr(line, "PAIR,tick=0,state=RUNNING,elapsed=70") != NULL);
  assert(strstr(line, ",pwm1=160,pwm2=240") != NULL);
  assert(strstr(line, ",enc1=-123,delta1=-100,invalid1=0,enc2=150,delta2=120\r\n") != NULL);
  puts("motor pair telemetry host tests passed");
  return 0;
}
