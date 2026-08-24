#include "battery_low_voltage.h"

#ifndef BATTERY_LOW_VOLTAGE_HOST_TEST
#include "adc.h"
#include "stm32f4xx_hal.h"
#endif

#include <stdint.h>

volatile uint16_t g_battery_voltage_mv;
volatile uint16_t g_battery_adc_raw;
volatile uint8_t g_battery_low_voltage_latched;
volatile uint8_t g_battery_adc_fault;

static uint32_t s_last_sample_ms;
static uint32_t s_low_duration_ms;
static uint8_t s_have_sample_time;

static void LatchLowVoltage(void)
{
  g_battery_low_voltage_latched = 1U;
}

void BatteryLowVoltage_Init(void)
{
  g_battery_voltage_mv = 0U;
  g_battery_adc_raw = 0U;
  g_battery_low_voltage_latched = 0U;
  g_battery_adc_fault = 0U;
  s_last_sample_ms = 0U;
  s_low_duration_ms = 0U;
  s_have_sample_time = 0U;
}

uint16_t BatteryLowVoltage_RawToMillivolts(uint16_t raw)
{
  uint32_t numerator = (uint32_t)raw * BATTERY_ADC_REFERENCE_MV *
                       BATTERY_DIVIDER_NUMERATOR;
  return (uint16_t)((numerator + (BATTERY_ADC_MAX_COUNTS / 2U)) /
                    BATTERY_ADC_MAX_COUNTS);
}

void BatteryLowVoltage_TestProcessMillivolts(uint16_t millivolts,
                                             uint32_t elapsed_ms)
{
  g_battery_voltage_mv = millivolts;
  if (g_battery_low_voltage_latched != 0U)
  {
    return;
  }

  if (millivolts < BATTERY_LOW_VOLTAGE_THRESHOLD_MV)
  {
    uint32_t remaining = UINT32_MAX - s_low_duration_ms;
    if (elapsed_ms > remaining)
    {
      s_low_duration_ms = UINT32_MAX;
    }
    else
    {
      s_low_duration_ms += elapsed_ms;
    }
    if (s_low_duration_ms >= BATTERY_LOW_VOLTAGE_CONFIRM_MS)
    {
      LatchLowVoltage();
    }
  }
  else
  {
    /* A recovered sample before confirmation cancels a transient voltage sag. */
    s_low_duration_ms = 0U;
  }
}

bool BatteryLowVoltage_IsLatched(void)
{
  return g_battery_low_voltage_latched != 0U;
}

void BatteryLowVoltage_Task(void)
{
#ifndef BATTERY_LOW_VOLTAGE_HOST_TEST
  uint32_t now = HAL_GetTick();
  uint32_t elapsed_ms;
  HAL_StatusTypeDef status;

  if (s_have_sample_time == 0U)
  {
    s_last_sample_ms = now;
    s_have_sample_time = 1U;
    return;
  }
  elapsed_ms = (uint32_t)(now - s_last_sample_ms);
  if (elapsed_ms < BATTERY_LOW_VOLTAGE_SAMPLE_MS)
  {
    return;
  }
  s_last_sample_ms = now;

  status = HAL_ADC_Start(&hadc1);
  if (status == HAL_OK)
  {
    status = HAL_ADC_PollForConversion(&hadc1, 2U);
  }
  if (status != HAL_OK)
  {
    (void)HAL_ADC_Stop(&hadc1);
    g_battery_adc_fault = 1U;
    LatchLowVoltage();
    return;
  }

  g_battery_adc_raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
  (void)HAL_ADC_Stop(&hadc1);
  BatteryLowVoltage_TestProcessMillivolts(
      BatteryLowVoltage_RawToMillivolts(g_battery_adc_raw), elapsed_ms);
#endif
}
