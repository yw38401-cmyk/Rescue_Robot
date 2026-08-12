#ifndef MOTOR_M4_TELEMETRY_H
#define MOTOR_M4_TELEMETRY_H

#include "main.h"

#include <stdint.h>

#define MOTOR_M4_TELEMETRY_PERIOD_MS 100U

extern volatile uint32_t g_motor_m4_telemetry_sent;
extern volatile uint32_t g_motor_m4_telemetry_dropped;

void MotorM4Telemetry_Init(void);
void MotorM4Telemetry_Task(void);
void MotorM4Telemetry_OnTxComplete(UART_HandleTypeDef *uart);
void MotorM4Telemetry_OnUartError(UART_HandleTypeDef *uart);

#endif /* MOTOR_M4_TELEMETRY_H */
