#include "motor_m3_telemetry.h"

#include "motor_m3_single_test.h"
#include "usart.h"

#include <stdbool.h>
#include <stddef.h>

#define MOTOR_M3_TELEMETRY_BUFFER_SIZE 128U

volatile uint32_t g_motor_m3_telemetry_sent = 0U;
volatile uint32_t g_motor_m3_telemetry_dropped = 0U;

static uint8_t s_tx_buffer[MOTOR_M3_TELEMETRY_BUFFER_SIZE];
static volatile bool s_tx_busy = false;
static uint32_t s_next_report_ms = 0U;

static size_t MotorM3Telemetry_AppendText(size_t position,
                                         const char *text)
{
  while ((*text != '\0') && (position < MOTOR_M3_TELEMETRY_BUFFER_SIZE))
  {
    s_tx_buffer[position] = (uint8_t)(*text);
    position++;
    text++;
  }
  return position;
}

static size_t MotorM3Telemetry_AppendU32(size_t position, uint32_t value)
{
  char reversed[10];
  size_t count = 0U;

  do
  {
    reversed[count] = (char)('0' + (value % 10U));
    count++;
    value /= 10U;
  } while ((value > 0U) && (count < sizeof(reversed)));

  while ((count > 0U) && (position < MOTOR_M3_TELEMETRY_BUFFER_SIZE))
  {
    count--;
    s_tx_buffer[position] = (uint8_t)reversed[count];
    position++;
  }
  return position;
}

static size_t MotorM3Telemetry_AppendI32(size_t position, int32_t value)
{
  uint32_t magnitude;

  if (value < 0)
  {
    if (position < MOTOR_M3_TELEMETRY_BUFFER_SIZE)
    {
      s_tx_buffer[position] = (uint8_t)'-';
      position++;
    }
    magnitude = (uint32_t)(-(value + 1));
    magnitude++;
  }
  else
  {
    magnitude = (uint32_t)value;
  }

  return MotorM3Telemetry_AppendU32(position, magnitude);
}

static const char *MotorM3Telemetry_StateName(MotorM3SingleState state)
{
  switch (state)
  {
    case MOTOR_M3_SINGLE_WAITING_START:
      return "WAITING";
    case MOTOR_M3_SINGLE_RUNNING:
      return "RUNNING";
    case MOTOR_M3_SINGLE_COMPLETE:
      return "COMPLETE";
    case MOTOR_M3_SINGLE_ABORTED:
      return "ABORTED";
    case MOTOR_M3_SINGLE_STALL_FAULT:
      return "STALL_FAULT";
    case MOTOR_M3_SINGLE_INIT_FAULT:
      return "INIT_FAULT";
    default:
      return "UNKNOWN";
  }
}

static uint16_t MotorM3Telemetry_BuildLine(uint32_t now)
{
  MotorM3SingleState state = g_motor_m3_single_state;
  uint32_t elapsed = g_motor_m3_single_elapsed_ms;
  int32_t encoder_total = g_motor_m3_single_encoder_total;
  int32_t run_delta = g_motor_m3_single_run_delta;
  uint32_t invalid_transitions = g_motor_m3_single_invalid_transitions;
  uint32_t pwm = 0U;
  size_t position = 0U;

  if (state == MOTOR_M3_SINGLE_RUNNING)
  {
    pwm = MOTOR_M3_SINGLE_PWM_COUNTS;
  }

  position = MotorM3Telemetry_AppendText(position, "M3,tick=");
  position = MotorM3Telemetry_AppendU32(position, now);
  position = MotorM3Telemetry_AppendText(position, ",state=");
  position = MotorM3Telemetry_AppendText(position,
                                         MotorM3Telemetry_StateName(state));
  position = MotorM3Telemetry_AppendText(position, ",elapsed=");
  position = MotorM3Telemetry_AppendU32(position, elapsed);
  position = MotorM3Telemetry_AppendText(position, ",pwm=");
  position = MotorM3Telemetry_AppendU32(position, pwm);
  position = MotorM3Telemetry_AppendText(position, ",enc=");
  position = MotorM3Telemetry_AppendI32(position, encoder_total);
  position = MotorM3Telemetry_AppendText(position, ",delta=");
  position = MotorM3Telemetry_AppendI32(position, run_delta);
  position = MotorM3Telemetry_AppendText(position, ",invalid=");
  position = MotorM3Telemetry_AppendU32(position, invalid_transitions);
  position = MotorM3Telemetry_AppendText(position, "\r\n");

  return (uint16_t)position;
}

void MotorM3Telemetry_Init(void)
{
  s_tx_busy = false;
  s_next_report_ms = HAL_GetTick();
  g_motor_m3_telemetry_sent = 0U;
  g_motor_m3_telemetry_dropped = 0U;
}

void MotorM3Telemetry_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint16_t length;
  HAL_StatusTypeDef result;

  if ((int32_t)(now - s_next_report_ms) < 0)
  {
    return;
  }

  s_next_report_ms = now + MOTOR_M3_TELEMETRY_PERIOD_MS;

  if (s_tx_busy)
  {
    g_motor_m3_telemetry_dropped++;
    return;
  }

  length = MotorM3Telemetry_BuildLine(now);
  s_tx_busy = true;
  result = HAL_UART_Transmit_IT(&huart4, s_tx_buffer, length);
  if (result == HAL_OK)
  {
    g_motor_m3_telemetry_sent++;
  }
  else
  {
    s_tx_busy = false;
    g_motor_m3_telemetry_dropped++;
  }
}

void MotorM3Telemetry_OnTxComplete(UART_HandleTypeDef *uart)
{
  if ((uart != NULL) && (uart->Instance == UART4))
  {
    s_tx_busy = false;
  }
}

void MotorM3Telemetry_OnUartError(UART_HandleTypeDef *uart)
{
  if ((uart != NULL) && (uart->Instance == UART4))
  {
    s_tx_busy = false;
    g_motor_m3_telemetry_dropped++;
  }
}
