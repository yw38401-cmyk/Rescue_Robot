#ifndef MOTOR_2S_TELEMETRY_H
#define MOTOR_2S_TELEMETRY_H

#include "stm32f4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * 本次上电时用户实测的2S Li-Po静置电压。
 * ADC在允许电机启动前采集32次静置原始值，并以此做单点比例换算。
 * 更换电池或重新测量静置电压后必须同步修改本值并重新构建。
 */
#define MOTOR_2S_TELEMETRY_REFERENCE_MV       7750U

/* 32次静置采样完成后为true；为false时不允许启动电机。 */
extern volatile bool g_motor_2s_voltage_ready;
/* 最近一次PC3/ADC1原始值。 */
extern volatile uint32_t g_motor_2s_adc_raw;
/* 上电前32次ADC原始值的平均值。 */
extern volatile uint32_t g_motor_2s_adc_reference_raw;
/* 按7.75 V单点比例换算的当前电池毫伏数。 */
extern volatile uint32_t g_motor_2s_battery_mv;
/* 本次上电以来记录到的最低电池毫伏数。 */
extern volatile uint32_t g_motor_2s_min_battery_mv;
/* ADC操作失败次数。 */
extern volatile uint32_t g_motor_2s_adc_error_count;
/* UART4文本发送失败次数。 */
extern volatile uint32_t g_motor_2s_uart_error_count;

/* 初始化后，在while(1)中持续调用Task；电压准备完成前禁止启动电机。 */
bool Motor2sTelemetry_Init(void);
void Motor2sTelemetry_Task(void);
bool Motor2sTelemetry_IsVoltageReady(void);

#endif /* MOTOR_2S_TELEMETRY_H */
