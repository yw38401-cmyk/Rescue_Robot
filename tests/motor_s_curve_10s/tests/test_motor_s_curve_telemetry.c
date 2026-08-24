#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "motor_s_curve_test.h"
#include "motor_s_curve_telemetry.h"
#include "usart.h"

volatile MotorSCurveState g_motor_s_curve_state;
volatile MotorSCurvePhase g_motor_s_curve_phase;
volatile uint32_t g_motor_s_curve_elapsed_ms;
volatile uint16_t g_motor_s_curve_left_pwm;
volatile uint16_t g_motor_s_curve_right_pwm;
volatile int32_t g_motor_s_curve_encoder[4];
volatile int32_t g_motor_s_curve_delta[4];
volatile uint32_t g_motor_s_curve_invalid_m1;
volatile uint32_t g_motor_s_curve_invalid_m3;
UART_HandleTypeDef huart4 = {UART4};
static char line[256];

uint32_t HAL_GetTick(void)
{
  return 0U;
}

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
  g_motor_s_curve_state = MOTOR_S_CURVE_RUNNING;
  g_motor_s_curve_phase = MOTOR_S_CURVE_PHASE_LEFT;
  g_motor_s_curve_elapsed_ms = 1000U;
  g_motor_s_curve_left_pwm = 0U;
  g_motor_s_curve_right_pwm = 420U;
  g_motor_s_curve_encoder[0] = g_motor_s_curve_delta[0] = -100;
  g_motor_s_curve_encoder[1] = g_motor_s_curve_delta[1] = 110;
  g_motor_s_curve_encoder[2] = g_motor_s_curve_delta[2] = -120;
  g_motor_s_curve_encoder[3] = g_motor_s_curve_delta[3] = 130;

  MotorSCurveTelemetry_Init();
  MotorSCurveTelemetry_Task();
  assert(strstr(line,
                "SCURVE,tick=0,state=RUNNING,phase=LEFT,elapsed=1000,"
                "left_pwm=0,right_pwm=420") != NULL);
  assert(strstr(line,
                ",e1=-100,d1=-100,e2=110,d2=110,e3=-120,d3=-120,"
                "e4=130,d4=130") != NULL);
  puts("motor S-curve telemetry host tests passed");
  return 0;
}
