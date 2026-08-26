#ifndef BATTERY_MONITOR_H
#define BATTERY_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"

/*
 * 控制板手册给出PC3采用100 kΩ/10 kΩ分压，名义倍率为11:1。
 * 整车无法在电池安装状态下安全接触测量端，因此本版明确采用名义值，
 * battery_mv只作近似诊断；欠压保护直接比较ADC原始计数。
 */
#define BATTERY_MONITOR_CALIBRATED             1U
#define BATTERY_MONITOR_ADC_REFERENCE_MV    3300U
#define BATTERY_MONITOR_ADC_FULL_SCALE      4095U
#define BATTERY_MONITOR_DIVIDER_NUMERATOR     11U
#define BATTERY_MONITOR_DIVIDER_DENOMINATOR    1U
/* 10.8 V * 4095 / (3.3 V * 11) = 1218 counts（向下取整）。 */
#define BATTERY_MONITOR_LOW_THRESHOLD_RAW    1218U
/* 1800 counts约等于15.95 V；3S不应达到，视为采样链路故障。 */
#define BATTERY_MONITOR_MAX_PLAUSIBLE_RAW    1800U
#define BATTERY_MONITOR_LOW_CONFIRM_MS        500U
#define BATTERY_MONITOR_SAMPLE_PERIOD_MS       50U

typedef enum
{
  BATTERY_MONITOR_UNINITIALIZED = 0,
  BATTERY_MONITOR_UNCALIBRATED = 1,
  BATTERY_MONITOR_READY = 2,
  BATTERY_MONITOR_LOW_LATCHED = 3,
  BATTERY_MONITOR_ADC_FAULT = 4
} BatteryMonitorState;

HAL_StatusTypeDef BatteryMonitor_Init(void);
void BatteryMonitor_Task(void);
bool BatteryMonitor_IsMotionSafe(void);
bool BatteryMonitor_IsSampleValid(void);
uint16_t BatteryMonitor_GetBatteryMv(void);
uint16_t BatteryMonitor_GetRawAdc(void);
BatteryMonitorState BatteryMonitor_GetState(void);

#endif
