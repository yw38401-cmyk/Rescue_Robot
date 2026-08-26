#include "battery_monitor.h"

#include "adc.h"

static BatteryMonitorState monitor_state = BATTERY_MONITOR_UNINITIALIZED;
static uint32_t last_sample_ms;
#if BATTERY_MONITOR_CALIBRATED
static uint32_t low_started_ms;
#endif
static uint16_t raw_adc;
static uint16_t battery_mv;
static bool sample_valid;
#if BATTERY_MONITOR_CALIBRATED
static bool low_timing;
#endif

static uint16_t ConvertRawToBatteryMv(uint16_t raw)
{
  uint64_t numerator = (uint64_t)raw *
      (uint64_t)BATTERY_MONITOR_ADC_REFERENCE_MV *
      (uint64_t)BATTERY_MONITOR_DIVIDER_NUMERATOR;
  uint32_t denominator = BATTERY_MONITOR_ADC_FULL_SCALE *
      BATTERY_MONITOR_DIVIDER_DENOMINATOR;
  return (uint16_t)((numerator + (denominator / 2U)) / denominator);
}

HAL_StatusTypeDef BatteryMonitor_Init(void)
{
  last_sample_ms = HAL_GetTick() - BATTERY_MONITOR_SAMPLE_PERIOD_MS;
#if BATTERY_MONITOR_CALIBRATED
  low_started_ms = 0U;
#endif
  raw_adc = 0U;
  battery_mv = 0U;
  sample_valid = false;
#if BATTERY_MONITOR_CALIBRATED
  low_timing = false;
#endif
  if (hadc1.Instance != ADC1)
  {
    monitor_state = BATTERY_MONITOR_ADC_FAULT;
    return HAL_ERROR;
  }
#if BATTERY_MONITOR_CALIBRATED
  monitor_state = BATTERY_MONITOR_READY;
#else
  monitor_state = BATTERY_MONITOR_UNCALIBRATED;
#endif
  return HAL_OK;
}

void BatteryMonitor_Task(void)
{
  uint32_t now = HAL_GetTick();
  if ((monitor_state == BATTERY_MONITOR_ADC_FAULT) ||
      (monitor_state == BATTERY_MONITOR_LOW_LATCHED) ||
      ((uint32_t)(now - last_sample_ms) < BATTERY_MONITOR_SAMPLE_PERIOD_MS))
  {
    return;
  }
  last_sample_ms = now;
  if ((HAL_ADC_Start(&hadc1) != HAL_OK) ||
      (HAL_ADC_PollForConversion(&hadc1, 1U) != HAL_OK))
  {
    (void)HAL_ADC_Stop(&hadc1);
    monitor_state = BATTERY_MONITOR_ADC_FAULT;
    sample_valid = false;
    battery_mv = 0U;
    return;
  }
  raw_adc = (uint16_t)HAL_ADC_GetValue(&hadc1);
  (void)HAL_ADC_Stop(&hadc1);
  if (raw_adc > BATTERY_MONITOR_MAX_PLAUSIBLE_RAW)
  {
    monitor_state = BATTERY_MONITOR_ADC_FAULT;
    sample_valid = false;
    battery_mv = 0U;
    return;
  }
  sample_valid = true;
#if BATTERY_MONITOR_CALIBRATED
  battery_mv = ConvertRawToBatteryMv(raw_adc);
  if (raw_adc < BATTERY_MONITOR_LOW_THRESHOLD_RAW)
  {
    if (!low_timing)
    {
      low_timing = true;
      low_started_ms = now;
    }
    else if ((uint32_t)(now - low_started_ms) >=
             BATTERY_MONITOR_LOW_CONFIRM_MS)
    {
      monitor_state = BATTERY_MONITOR_LOW_LATCHED;
    }
  }
  else
  {
    low_timing = false;
  }
#else
  /* 原始ADC可用于标定记录，但未校准值不得冒充电池毫伏。 */
  (void)ConvertRawToBatteryMv;
  battery_mv = 0U;
#endif
}

bool BatteryMonitor_IsMotionSafe(void)
{
  return (monitor_state == BATTERY_MONITOR_READY) && sample_valid;
}

bool BatteryMonitor_IsSampleValid(void) { return sample_valid; }
uint16_t BatteryMonitor_GetBatteryMv(void) { return battery_mv; }
uint16_t BatteryMonitor_GetRawAdc(void) { return raw_adc; }
BatteryMonitorState BatteryMonitor_GetState(void) { return monitor_state; }
