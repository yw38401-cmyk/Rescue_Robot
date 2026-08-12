#include "motor_m1_m2_telemetry.h"

#include "motor_m1_m2_independent_test.h"
#include "usart.h"

#include <stdbool.h>
#include <stddef.h>

#define MOTOR_PAIR_TELEMETRY_BUFFER_SIZE 192U

volatile uint32_t g_motor_pair_telemetry_sent = 0U;
volatile uint32_t g_motor_pair_telemetry_dropped = 0U;

static uint8_t s_tx_buffer[MOTOR_PAIR_TELEMETRY_BUFFER_SIZE];
static volatile bool s_tx_busy;
static uint32_t s_next_report_ms;

static size_t AppendText(size_t position, const char *text)
{
  while ((*text != '\0') &&
         (position < MOTOR_PAIR_TELEMETRY_BUFFER_SIZE))
  {
    s_tx_buffer[position] = (uint8_t)(*text);
    position++;
    text++;
  }
  return position;
}

static size_t AppendU32(size_t position, uint32_t value)
{
  char reversed[10];
  size_t count = 0U;

  if (value == 0U)
  {
    if (position < MOTOR_PAIR_TELEMETRY_BUFFER_SIZE)
    {
      s_tx_buffer[position++] = (uint8_t)'0';
    }
    return position;
  }

  while ((value > 0U) && (count < sizeof(reversed)))
  {
    reversed[count++] = (char)('0' + (value % 10U));
    value /= 10U;
  }
  while ((count > 0U) &&
         (position < MOTOR_PAIR_TELEMETRY_BUFFER_SIZE))
  {
    s_tx_buffer[position++] = (uint8_t)reversed[--count];
  }
  return position;
}

static size_t AppendI32(size_t position, int32_t value)
{
  uint32_t magnitude;

  if (value < 0)
  {
    if (position < MOTOR_PAIR_TELEMETRY_BUFFER_SIZE)
    {
      s_tx_buffer[position++] = (uint8_t)'-';
    }
    magnitude = (uint32_t)(-(value + 1));
    magnitude++;
  }
  else
  {
    magnitude = (uint32_t)value;
  }
  return AppendU32(position, magnitude);
}

static const char *StateName(MotorPairState state)
{
  switch (state)
  {
    case MOTOR_PAIR_WAITING_START:
      return "WAITING";
    case MOTOR_PAIR_RUNNING:
      return "RUNNING";
    case MOTOR_PAIR_COMPLETE:
      return "COMPLETE";
    case MOTOR_PAIR_ABORTED:
      return "ABORTED";
    case MOTOR_PAIR_M1_STALL_FAULT:
      return "M1_STALL";
    case MOTOR_PAIR_M2_STALL_FAULT:
      return "M2_STALL";
    case MOTOR_PAIR_INIT_FAULT:
      return "INIT_FAULT";
    default:
      return "UNKNOWN";
  }
}

static uint16_t BuildLine(uint32_t now)
{
  MotorPairState state = g_motor_pair_state;
  size_t position = 0U;
  uint32_t pwm1 = 0U;
  uint32_t pwm2 = 0U;

  if (state == MOTOR_PAIR_RUNNING)
  {
    pwm1 = MOTOR_PAIR_M1_PWM_COUNTS;
    pwm2 = MOTOR_PAIR_M2_PWM_COUNTS;
  }

  position = AppendText(position, "PAIR,tick=");
  position = AppendU32(position, now);
  position = AppendText(position, ",state=");
  position = AppendText(position, StateName(state));
  position = AppendText(position, ",elapsed=");
  position = AppendU32(position, g_motor_pair_elapsed_ms);
  position = AppendText(position, ",pwm1=");
  position = AppendU32(position, pwm1);
  position = AppendText(position, ",pwm2=");
  position = AppendU32(position, pwm2);
  position = AppendText(position, ",enc1=");
  position = AppendI32(position, g_motor_pair_m1_encoder);
  position = AppendText(position, ",delta1=");
  position = AppendI32(position, g_motor_pair_m1_delta);
  position = AppendText(position, ",invalid1=");
  position = AppendU32(position, g_motor_pair_m1_invalid);
  position = AppendText(position, ",enc2=");
  position = AppendI32(position, g_motor_pair_m2_encoder);
  position = AppendText(position, ",delta2=");
  position = AppendI32(position, g_motor_pair_m2_delta);
  position = AppendText(position, "\r\n");
  return (uint16_t)position;
}

void MotorPairTelemetry_Init(void)
{
  s_tx_busy = false;
  s_next_report_ms = HAL_GetTick();
  g_motor_pair_telemetry_sent = 0U;
  g_motor_pair_telemetry_dropped = 0U;
}

void MotorPairTelemetry_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint16_t length;
  HAL_StatusTypeDef result;

  if ((int32_t)(now - s_next_report_ms) < 0)
  {
    return;
  }
  s_next_report_ms += MOTOR_PAIR_TELEMETRY_PERIOD_MS;

  if (s_tx_busy)
  {
    g_motor_pair_telemetry_dropped++;
    return;
  }

  length = BuildLine(now);
  s_tx_busy = true;
  result = HAL_UART_Transmit_IT(&huart4, s_tx_buffer, length);
  if (result != HAL_OK)
  {
    s_tx_busy = false;
    g_motor_pair_telemetry_dropped++;
  }
  else
  {
    g_motor_pair_telemetry_sent++;
  }
}

void MotorPairTelemetry_OnTxComplete(UART_HandleTypeDef *uart)
{
  if (uart == &huart4)
  {
    s_tx_busy = false;
  }
}

void MotorPairTelemetry_OnUartError(UART_HandleTypeDef *uart)
{
  if (uart == &huart4)
  {
    s_tx_busy = false;
    g_motor_pair_telemetry_dropped++;
  }
}
