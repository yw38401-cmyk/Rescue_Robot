#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "adc.h"
#include "battery_monitor.h"

uint32_t mock_adc1_instance;
ADC_HandleTypeDef hadc1 = {ADC1};
static uint32_t mock_tick;
static uint32_t mock_raw;
static HAL_StatusTypeDef mock_adc_result = HAL_OK;

uint32_t HAL_GetTick(void) { return mock_tick; }
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *adc)
{
  (void)adc;
  return mock_adc_result;
}
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *adc,
                                            uint32_t timeout)
{
  (void)adc; (void)timeout;
  return mock_adc_result;
}
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *adc)
{
  (void)adc;
  return mock_raw;
}
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *adc)
{
  (void)adc;
  return HAL_OK;
}

int main(void)
{
  mock_tick = 0U;
  mock_raw = 1400U;
  assert(BatteryMonitor_Init() == HAL_OK);
  assert(BatteryMonitor_GetState() == BATTERY_MONITOR_READY);
  assert(!BatteryMonitor_IsMotionSafe());
  BatteryMonitor_Task();
  assert(BatteryMonitor_IsSampleValid());
  assert(BatteryMonitor_GetRawAdc() == 1400U);
  assert(BatteryMonitor_GetBatteryMv() ==
      (uint16_t)(((uint64_t)1400U * BATTERY_MONITOR_ADC_REFERENCE_MV *
                  BATTERY_MONITOR_DIVIDER_NUMERATOR +
                  ((BATTERY_MONITOR_ADC_FULL_SCALE *
                    BATTERY_MONITOR_DIVIDER_DENOMINATOR) / 2U)) /
                 (BATTERY_MONITOR_ADC_FULL_SCALE *
                  BATTERY_MONITOR_DIVIDER_DENOMINATOR)));
  assert(BatteryMonitor_IsMotionSafe());

  mock_tick = 50U;
  mock_raw = BATTERY_MONITOR_LOW_THRESHOLD_RAW;
  BatteryMonitor_Task();
  assert(BatteryMonitor_GetState() == BATTERY_MONITOR_READY);
  mock_tick = 550U;
  BatteryMonitor_Task();
  assert(BatteryMonitor_GetState() == BATTERY_MONITOR_READY);

  mock_tick = 600U;
  mock_raw = BATTERY_MONITOR_LOW_THRESHOLD_RAW - 1U;
  BatteryMonitor_Task();
  assert(BatteryMonitor_GetState() == BATTERY_MONITOR_READY);
  mock_tick = 1100U;
  BatteryMonitor_Task();
  assert(BatteryMonitor_GetState() == BATTERY_MONITOR_LOW_LATCHED);
  assert(!BatteryMonitor_IsMotionSafe());

  mock_tick = 0U;
  mock_raw = 1400U;
  assert(BatteryMonitor_Init() == HAL_OK);
  mock_tick = 50U;
  mock_raw = BATTERY_MONITOR_LOW_THRESHOLD_RAW - 1U;
  BatteryMonitor_Task();
  assert(BatteryMonitor_GetState() == BATTERY_MONITOR_READY);
  mock_tick = 500U;
  mock_raw = BATTERY_MONITOR_LOW_THRESHOLD_RAW;
  BatteryMonitor_Task();
  assert(BatteryMonitor_GetState() == BATTERY_MONITOR_READY);
  mock_tick = 550U;
  BatteryMonitor_Task();
  assert(BatteryMonitor_GetState() == BATTERY_MONITOR_READY);

  mock_tick = 0U;
  mock_raw = 1400U;
  assert(BatteryMonitor_Init() == HAL_OK);
  mock_adc_result = HAL_ERROR;
  BatteryMonitor_Task();
  assert(BatteryMonitor_GetState() == BATTERY_MONITOR_ADC_FAULT);
  assert(!BatteryMonitor_IsSampleValid());
  assert(!BatteryMonitor_IsMotionSafe());

  mock_adc_result = HAL_OK;
  mock_tick = 0U;
  mock_raw = 2000U;
  assert(BatteryMonitor_Init() == HAL_OK);
  BatteryMonitor_Task();
  assert(BatteryMonitor_GetState() == BATTERY_MONITOR_ADC_FAULT);
  assert(!BatteryMonitor_IsMotionSafe());
  puts("battery_monitor host tests passed");
  return 0;
}
