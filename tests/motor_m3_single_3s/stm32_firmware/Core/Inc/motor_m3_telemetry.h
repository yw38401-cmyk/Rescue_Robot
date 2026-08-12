#ifndef MOTOR_M3_TELEMETRY_H
#define MOTOR_M3_TELEMETRY_H

#include "main.h"

#include <stdint.h>

#define MOTOR_M3_TELEMETRY_PERIOD_MS 100U

extern volatile uint32_t g_motor_m3_telemetry_sent;
extern volatile uint32_t g_motor_m3_telemetry_dropped;

void MotorM3Telemetry_Init(void);
void MotorM3Telemetry_Task(void);
void MotorM3Telemetry_OnTxComplete(UART_HandleTypeDef *uart);
void MotorM3Telemetry_OnUartError(UART_HandleTypeDef *uart);

#endif /* MOTOR_M3_TELEMETRY_H */
