#ifndef BATTERY_MONITOR_H
#define BATTERY_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"

/*
 * PC3按控制板100 kΩ/10 kΩ名义分压设计。2026-08-27使用整车
 * 主电源入口可调电源实测10.85～12.60 V，稳态ADC中位数为
 * 1229～1429 counts。过原点拟合为113.323 counts/V，等效分压
 * 倍率10.950:1。battery_mv用于静态诊断；欠压保护仍直接比较
 * ADC原始计数，避免整数毫伏换算影响安全边界。
 */
#define BATTERY_MONITOR_CALIBRATED             1U
#define BATTERY_MONITOR_ADC_REFERENCE_MV    3300U
#define BATTERY_MONITOR_ADC_FULL_SCALE      4095U
#define BATTERY_MONITOR_DIVIDER_NUMERATOR   1095U
#define BATTERY_MONITOR_DIVIDER_DENOMINATOR  100U
/* 实测3S 10.50 V（3.50 V/节）对应约1190 counts。 */
#define BATTERY_MONITOR_LOW_THRESHOLD_RAW    1190U
/* 标定换算下1800 counts约等于15.88 V；3S不应达到。 */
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
