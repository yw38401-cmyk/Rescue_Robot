#ifndef BATTERY_LOW_VOLTAGE_H
#define BATTERY_LOW_VOLTAGE_H

#include <stdbool.h>
#include <stdint.h>

/*
 * PC3 / ADC1_IN13 measures the 3S battery through the board's 100 kOhm /
 * 10 kOhm divider.  10.8 V is the conservative pre-calibration threshold;
 * verify it against a multimeter under load before freezing competition use.
 */
#ifndef BATTERY_LOW_VOLTAGE_THRESHOLD_MV
#define BATTERY_LOW_VOLTAGE_THRESHOLD_MV 10800U
#endif
#ifndef BATTERY_LOW_VOLTAGE_CONFIRM_MS
#define BATTERY_LOW_VOLTAGE_CONFIRM_MS 500U
#endif
#define BATTERY_LOW_VOLTAGE_SAMPLE_MS 20U
#define BATTERY_ADC_REFERENCE_MV 3300U
#define BATTERY_ADC_MAX_COUNTS 4095U
#define BATTERY_DIVIDER_NUMERATOR 11U

extern volatile uint16_t g_battery_voltage_mv;
extern volatile uint16_t g_battery_adc_raw;
extern volatile uint8_t g_battery_low_voltage_latched;
extern volatile uint8_t g_battery_adc_fault;

void BatteryLowVoltage_Init(void);
void BatteryLowVoltage_Task(void);
bool BatteryLowVoltage_IsLatched(void);
uint16_t BatteryLowVoltage_RawToMillivolts(uint16_t raw);

/* Host-test hook: the production task obtains this value from ADC1. */
void BatteryLowVoltage_TestProcessMillivolts(uint16_t millivolts,
                                             uint32_t elapsed_ms);

#endif /* BATTERY_LOW_VOLTAGE_H */
