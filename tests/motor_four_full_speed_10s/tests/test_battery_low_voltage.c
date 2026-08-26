#include <assert.h>
#include <stdio.h>

#include "battery_low_voltage.h"

int main(void)
{
  unsigned int index;

  BatteryLowVoltage_Init();
  assert(BatteryLowVoltage_RawToMillivolts(0U) == 0U);
  assert(BatteryLowVoltage_RawToMillivolts(4095U) == 36300U);
  assert(!BatteryLowVoltage_IsLatched());

  /* 480 ms below 10.8 V is not enough to lock. */
  for (index = 0U; index < 24U; ++index)
  {
    BatteryLowVoltage_TestProcessMillivolts(10799U, 20U);
  }
  assert(!BatteryLowVoltage_IsLatched());

  /* A healthy sample cancels a short motor-start sag. */
  BatteryLowVoltage_TestProcessMillivolts(11000U, 20U);
  for (index = 0U; index < 24U; ++index)
  {
    BatteryLowVoltage_TestProcessMillivolts(10000U, 20U);
  }
  assert(!BatteryLowVoltage_IsLatched());

  /* The 25th consecutive 20 ms low sample reaches 500 ms and latches. */
  BatteryLowVoltage_TestProcessMillivolts(10000U, 20U);
  assert(BatteryLowVoltage_IsLatched());

  /* Recovery cannot silently restart the robot; reset is required. */
  BatteryLowVoltage_TestProcessMillivolts(12600U, 1000U);
  assert(BatteryLowVoltage_IsLatched());

  puts("battery low-voltage latch tests passed");
  return 0;
}
