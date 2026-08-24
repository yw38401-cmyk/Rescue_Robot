#include "motor_s_curve_telemetry.h"

#include "motor_s_curve_test.h"
#include "usart.h"

#include <stdbool.h>
#include <stddef.h>

#define BUFFER_SIZE 256U

static uint8_t s_buffer[BUFFER_SIZE];
static volatile bool s_busy;
static uint32_t s_next_ms;

static size_t Text(size_t position, const char *text)
{
  while ((*text != '\0') && (position < BUFFER_SIZE))
  {
    s_buffer[position++] = (uint8_t)(*text++);
  }
  return position;
}

static size_t U32(size_t position, uint32_t value)
{
  char digits[10];
  size_t count = 0U;

  if (value == 0U)
  {
    if (position < BUFFER_SIZE)
    {
      s_buffer[position++] = (uint8_t)'0';
    }
    return position;
  }
  while ((value > 0U) && (count < sizeof(digits)))
  {
    digits[count++] = (char)('0' + value % 10U);
    value /= 10U;
  }
  while ((count > 0U) && (position < BUFFER_SIZE))
  {
    s_buffer[position++] = (uint8_t)digits[--count];
  }
  return position;
}

static size_t I32(size_t position, int32_t value)
{
  uint32_t magnitude;

  if (value < 0)
  {
    if (position < BUFFER_SIZE)
    {
      s_buffer[position++] = (uint8_t)'-';
    }
    magnitude = (uint32_t)(-(value + 1));
    magnitude++;
  }
  else
  {
    magnitude = (uint32_t)value;
  }
  return U32(position, magnitude);
}

static const char *StateName(MotorSCurveState state)
{
  switch (state)
  {
    case MOTOR_S_CURVE_WAITING_START: return "WAITING";
    case MOTOR_S_CURVE_RUNNING: return "RUNNING";
    case MOTOR_S_CURVE_COMPLETE: return "COMPLETE";
    case MOTOR_S_CURVE_ABORTED: return "ABORTED";
    case MOTOR_S_CURVE_M1_STALL: return "M1_STALL";
    case MOTOR_S_CURVE_M2_STALL: return "M2_STALL";
    case MOTOR_S_CURVE_M3_STALL: return "M3_STALL";
    case MOTOR_S_CURVE_M4_STALL: return "M4_STALL";
    case MOTOR_S_CURVE_INIT_FAULT: return "INIT_FAULT";
    default: return "UNKNOWN";
  }
}

static const char *PhaseName(MotorSCurvePhase phase)
{
  switch (phase)
  {
    case MOTOR_S_CURVE_PHASE_WAITING: return "WAIT";
    case MOTOR_S_CURVE_PHASE_RAMP: return "RAMP";
    case MOTOR_S_CURVE_PHASE_STRAIGHT: return "STRAIGHT";
    case MOTOR_S_CURVE_PHASE_LEFT: return "LEFT";
    case MOTOR_S_CURVE_PHASE_RIGHT: return "RIGHT";
    case MOTOR_S_CURVE_PHASE_STOPPED: return "STOPPED";
    default: return "UNKNOWN";
  }
}

static uint16_t Build(uint32_t now)
{
  size_t position = 0U;
  unsigned int index;

  position = Text(position, "SCURVE,tick=");
  position = U32(position, now);
  position = Text(position, ",state=");
  position = Text(position, StateName(g_motor_s_curve_state));
  position = Text(position, ",phase=");
  position = Text(position, PhaseName(g_motor_s_curve_phase));
  position = Text(position, ",elapsed=");
  position = U32(position, g_motor_s_curve_elapsed_ms);
  position = Text(position, ",left_pwm=");
  position = U32(position, g_motor_s_curve_left_pwm);
  position = Text(position, ",right_pwm=");
  position = U32(position, g_motor_s_curve_right_pwm);
  for (index = 0U; index < 4U; index++)
  {
    position = Text(position, ",e");
    position = U32(position, index + 1U);
    position = Text(position, "=");
    position = I32(position, g_motor_s_curve_encoder[index]);
    position = Text(position, ",d");
    position = U32(position, index + 1U);
    position = Text(position, "=");
    position = I32(position, g_motor_s_curve_delta[index]);
  }
  position = Text(position, ",inv1=");
  position = U32(position, g_motor_s_curve_invalid_m1);
  position = Text(position, ",inv3=");
  position = U32(position, g_motor_s_curve_invalid_m3);
  position = Text(position, "\r\n");
  return (uint16_t)position;
}

void MotorSCurveTelemetry_Init(void)
{
  s_busy = false;
  s_next_ms = HAL_GetTick();
}

void MotorSCurveTelemetry_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint16_t length;

  if ((int32_t)(now - s_next_ms) < 0)
  {
    return;
  }
  s_next_ms += MOTOR_S_CURVE_TELEMETRY_PERIOD_MS;
  if (s_busy)
  {
    return;
  }

  length = Build(now);
  s_busy = true;
  if (HAL_UART_Transmit_IT(&huart4, s_buffer, length) != HAL_OK)
  {
    s_busy = false;
  }
}

void MotorSCurveTelemetry_OnTxComplete(UART_HandleTypeDef *uart)
{
  if (uart == &huart4)
  {
    s_busy = false;
  }
}

void MotorSCurveTelemetry_OnUartError(UART_HandleTypeDef *uart)
{
  if (uart == &huart4)
  {
    s_busy = false;
  }
}
