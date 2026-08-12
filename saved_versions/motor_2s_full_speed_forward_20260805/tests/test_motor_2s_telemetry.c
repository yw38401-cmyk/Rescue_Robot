#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "motor_2s_telemetry.h"
#include "motor_forward_20s_test.h"

ADC_HandleTypeDef hadc1 = {ADC1};
UART_HandleTypeDef huart4 = {UART4};
GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};

volatile MotorForward20sState g_motor_forward_20s_state =
    MOTOR_FORWARD_20S_WAITING_CHECK;
volatile uint32_t g_motor_forward_20s_elapsed_ms = 0U;
volatile int32_t g_motor_forward_20s_m3_encoder_total = 0;
volatile int32_t g_motor_forward_20s_m4_encoder_total = 0;
volatile int32_t g_motor_forward_20s_last_m3_delta = 0;
volatile int32_t g_motor_forward_20s_last_m4_delta = 0;
volatile uint32_t g_motor_forward_20s_m3_invalid_transitions = 0U;
volatile MotorForward20sAbortReason g_motor_forward_20s_abort_reason =
    MOTOR_FORWARD_20S_ABORT_NONE;
volatile bool g_pb3_buzzer_active = false;

static uint32_t mock_tick;
static uint32_t mock_adc_value;
static bool mock_adc_started;
static char mock_uart_line[384];
static uint32_t mock_uart_calls;

uint32_t HAL_GetTick(void)
{
  return mock_tick;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  (void)port;
  (void)pin;
  return GPIO_PIN_SET;
}

HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *adc)
{
  assert(adc == &hadc1);
  mock_adc_started = true;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *adc,
                                            uint32_t timeout)
{
  assert(adc == &hadc1);
  assert(timeout == 5U);
  return mock_adc_started ? HAL_OK : HAL_TIMEOUT;
}

uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *adc)
{
  assert(adc == &hadc1);
  return mock_adc_value;
}

HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *adc)
{
  assert(adc == &hadc1);
  mock_adc_started = false;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart,
                                    const uint8_t *data,
                                    uint16_t length,
                                    uint32_t timeout)
{
  assert(uart == &huart4);
  assert(timeout == 20U);
  assert(length < sizeof(mock_uart_line));
  memcpy(mock_uart_line, data, length);
  mock_uart_line[length] = '\0';
  mock_uart_calls++;
  return HAL_OK;
}

static void Sample(uint32_t raw)
{
  mock_adc_value = raw;
  mock_tick += 10U;
  Motor2sTelemetry_Task();
}

int main(void)
{
  uint32_t i;

  assert(Motor2sTelemetry_Init());
  assert(!Motor2sTelemetry_IsVoltageReady());

  for (i = 0U; i < 32U; i++)
  {
    Sample(2000U);
  }

  assert(Motor2sTelemetry_IsVoltageReady());
  assert(g_motor_2s_adc_reference_raw == 2000U);
  assert(g_motor_2s_battery_mv == 7750U);
  assert(g_motor_2s_min_battery_mv == 7750U);

  g_motor_forward_20s_state = MOTOR_FORWARD_20S_RUNNING;
  g_motor_forward_20s_elapsed_ms = 1200U;
  g_motor_forward_20s_m3_encoder_total = 1234;
  g_motor_forward_20s_m4_encoder_total = -1200;
  Sample(1500U);
  mock_tick += 100U;
  Motor2sTelemetry_Task();

  assert(g_motor_2s_battery_mv == 5813U);
  assert(g_motor_2s_min_battery_mv == 5813U);
  assert(strstr(mock_uart_line, "state=3") != NULL);
  assert(strstr(mock_uart_line, "battery_mv=5813") != NULL);
  assert(strstr(mock_uart_line, "min_mv=5813") != NULL);
  assert(strstr(mock_uart_line, "m3_total=1234") != NULL);
  assert(strstr(mock_uart_line, "m4_total=-1200") != NULL);
  assert(strstr(mock_uart_line, "abort=0") != NULL);
  assert(strstr(mock_uart_line, "buzzer=0") != NULL);
  assert(strstr(mock_uart_line, "key_start=0") != NULL);
  assert(strstr(mock_uart_line, "key_red=0") != NULL);
  assert(strstr(mock_uart_line, "key_blue=0") != NULL);

  /* 蜂鸣器变化应立即上报，不必等待500 ms停车周期。 */
  g_pb3_buzzer_active = true;
  mock_tick += 1U;
  Motor2sTelemetry_Task();
  assert(strstr(mock_uart_line, "buzzer=1") != NULL);

  puts("motor_2s_telemetry host tests passed");
  return 0;
}
