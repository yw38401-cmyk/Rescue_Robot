#include "motor_four_wheel_telemetry.h"

#include "motor_four_wheel_test.h"
#include "usart.h"

#include <stdbool.h>
#include <stddef.h>

#define BUFFER_SIZE 224U

static uint8_t s_buffer[BUFFER_SIZE];
static volatile bool s_busy;
static uint32_t s_next_ms;

static size_t Text(size_t p, const char *s)
{
  while ((*s != '\0') && (p < BUFFER_SIZE))
  {
    s_buffer[p++] = (uint8_t)(*s++);
  }
  return p;
}

static size_t U32(size_t p, uint32_t value)
{
  char digits[10];
  size_t count = 0U;
  if (value == 0U)
  {
    if (p < BUFFER_SIZE) s_buffer[p++] = (uint8_t)'0';
    return p;
  }
  while ((value > 0U) && (count < sizeof(digits)))
  {
    digits[count++] = (char)('0' + value % 10U);
    value /= 10U;
  }
  while ((count > 0U) && (p < BUFFER_SIZE)) s_buffer[p++] = (uint8_t)digits[--count];
  return p;
}

static size_t I32(size_t p, int32_t value)
{
  uint32_t magnitude;
  if (value < 0)
  {
    if (p < BUFFER_SIZE) s_buffer[p++] = (uint8_t)'-';
    magnitude = (uint32_t)(-(value + 1));
    magnitude++;
  }
  else
  {
    magnitude = (uint32_t)value;
  }
  return U32(p, magnitude);
}

static const char *StateName(MotorFourState state)
{
  switch (state)
  {
    case MOTOR_FOUR_WAITING_START: return "WAITING";
    case MOTOR_FOUR_RUNNING: return "RUNNING";
    case MOTOR_FOUR_COMPLETE: return "COMPLETE";
    case MOTOR_FOUR_ABORTED: return "ABORTED";
    case MOTOR_FOUR_M1_STALL: return "M1_STALL";
    case MOTOR_FOUR_M2_STALL: return "M2_STALL";
    case MOTOR_FOUR_M3_STALL: return "M3_STALL";
    case MOTOR_FOUR_M4_STALL: return "M4_STALL";
    case MOTOR_FOUR_INIT_FAULT: return "INIT_FAULT";
    case MOTOR_FOUR_WAITING_NEXT: return "WAIT_NEXT";
    default: return "UNKNOWN";
  }
}

static uint16_t Build(uint32_t now)
{
  size_t p = 0U;
  unsigned int index;
  uint32_t pwm = g_motor_four_command_pwm;

#ifdef MOTOR_FOUR_PWM_SWEEP_65MM
  p = Text(p, "PWM65,tick="); p = U32(p, now);
#else
  p = Text(p, "FULL15,tick="); p = U32(p, now);
#endif
  p = Text(p, ",state="); p = Text(p, StateName(g_motor_four_state));
  p = Text(p, ",elapsed="); p = U32(p, g_motor_four_elapsed_ms);
  p = Text(p, ",pwm="); p = U32(p, pwm);
  p = Text(p, ",dist="); p = U32(p, g_motor_four_distance_counts);
#ifdef MOTOR_FOUR_PWM_SWEEP_65MM
  p = Text(p, ",level="); p = U32(p, (uint32_t)g_motor_four_sweep_level + 1U);
  p = Text(p, ",selected="); p = U32(p, g_motor_four_selected_pwm);
  p = Text(p, ",dtgt="); p = U32(p, g_motor_four_selected_distance_counts);
#else
  p = Text(p, ",dtgt="); p = U32(p, MOTOR_FOUR_DISTANCE_TARGET_COUNTS);
#endif
  for (index = 0U; index < 4U; index++)
  {
    p = Text(p, ",e"); p = U32(p, index + 1U); p = Text(p, "=");
    p = I32(p, g_motor_four_encoder[index]);
    p = Text(p, ",d"); p = U32(p, index + 1U); p = Text(p, "=");
    p = I32(p, g_motor_four_delta[index]);
  }
  p = Text(p, ",inv1="); p = U32(p, g_motor_four_invalid_m1);
  p = Text(p, ",inv3="); p = U32(p, g_motor_four_invalid_m3);
  p = Text(p, "\r\n");
  return (uint16_t)p;
}

void MotorFourTelemetry_Init(void)
{
  s_busy = false;
  s_next_ms = HAL_GetTick();
}

void MotorFourTelemetry_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint16_t length;
  if ((int32_t)(now - s_next_ms) < 0) return;
  s_next_ms += MOTOR_FOUR_TELEMETRY_PERIOD_MS;
  if (s_busy) return;
  length = Build(now);
  s_busy = true;
  if (HAL_UART_Transmit_IT(&huart4, s_buffer, length) != HAL_OK) s_busy = false;
}

void MotorFourTelemetry_OnTxComplete(UART_HandleTypeDef *uart)
{
  if (uart == &huart4) s_busy = false;
}

void MotorFourTelemetry_OnUartError(UART_HandleTypeDef *uart)
{
  if (uart == &huart4) s_busy = false;
}
