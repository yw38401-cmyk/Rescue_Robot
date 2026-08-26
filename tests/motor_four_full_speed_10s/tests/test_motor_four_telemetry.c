#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "motor_four_wheel_test.h"
#include "motor_four_wheel_telemetry.h"
#include "battery_low_voltage.h"
#include "usart.h"

volatile MotorFourState g_motor_four_state;
volatile uint32_t g_motor_four_elapsed_ms;
volatile uint16_t g_motor_four_command_pwm;
volatile int32_t g_motor_four_encoder[4];
volatile int32_t g_motor_four_delta[4];
volatile uint32_t g_motor_four_invalid_m1;
volatile uint32_t g_motor_four_invalid_m3;
volatile uint16_t g_battery_voltage_mv;
volatile uint16_t g_battery_adc_raw;
volatile uint8_t g_battery_low_voltage_latched;
volatile uint8_t g_battery_adc_fault;
UART_HandleTypeDef huart4 = {UART4};
static char line[224];
uint32_t HAL_GetTick(void) { return 0U; }
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t length)
{
  assert(uart == &huart4 && length < sizeof(line));
  memcpy(line, data, length); line[length] = '\0'; return HAL_OK;
}
int main(void)
{
  g_motor_four_state = MOTOR_FOUR_RUNNING; g_motor_four_elapsed_ms = 500U;
  g_motor_four_command_pwm = 1049U;
  g_motor_four_encoder[0] = g_motor_four_delta[0] = -100;
  g_motor_four_encoder[1] = g_motor_four_delta[1] = 110;
  g_motor_four_encoder[2] = g_motor_four_delta[2] = -120;
  g_motor_four_encoder[3] = g_motor_four_delta[3] = 130;
  g_battery_voltage_mv = 12345U;
  g_battery_adc_raw = 1393U;
  MotorFourTelemetry_Init(); MotorFourTelemetry_Task();
  assert(strstr(line, "FULL10,tick=0,state=RUNNING,elapsed=500,pwm=1049") != NULL);
  assert(strstr(line, ",e1=-100,d1=-100,e2=110,d2=110,e3=-120,d3=-120,e4=130,d4=130") != NULL);
  assert(strstr(line, ",bat=12345,braw=1393,blow=0,badcf=0") != NULL);
  puts("motor four telemetry host tests passed"); return 0;
}
