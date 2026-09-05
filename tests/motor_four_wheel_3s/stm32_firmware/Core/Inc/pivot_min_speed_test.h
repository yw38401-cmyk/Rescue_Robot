#ifndef PIVOT_MIN_SPEED_TEST_H
#define PIVOT_MIN_SPEED_TEST_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  PIVOT_SWEEP_WAITING = 0,
  PIVOT_SWEEP_RAMP = 1,
  PIVOT_SWEEP_HOLD = 2,
  PIVOT_SWEEP_SETTLE = 3,
  PIVOT_SWEEP_COMPLETE = 4,
  PIVOT_SWEEP_ABORTED = 5,
  PIVOT_SWEEP_M1_STALL = 6,
  PIVOT_SWEEP_M2_STALL = 7,
  PIVOT_SWEEP_M3_STALL = 8,
  PIVOT_SWEEP_M4_STALL = 9,
  PIVOT_SWEEP_INIT_FAULT = 10,
  PIVOT_SWEEP_LOW_VOLTAGE = 11
} PivotSweepState;

extern volatile PivotSweepState g_pivot_sweep_state;
extern volatile uint8_t g_pivot_sweep_stage;
extern volatile uint16_t g_pivot_sweep_target_counts;
extern volatile uint16_t g_pivot_sweep_pwm[4];
extern volatile int32_t g_pivot_sweep_speed_x100[4];
extern volatile int32_t g_pivot_sweep_encoder[4];
extern volatile uint16_t g_pivot_sweep_minimum_pass_counts;
extern volatile uint16_t g_pivot_sweep_battery_raw;

bool PivotMinSpeed_Init(void);
void PivotMinSpeed_Task(void);
void PivotMinSpeed_EmergencyStop(void);
void PivotMinSpeed_OnEncoderEdge(uint16_t pin);

#endif
