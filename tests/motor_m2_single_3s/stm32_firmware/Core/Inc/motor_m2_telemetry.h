#ifndef MOTOR_M2_TELEMETRY_H
#define MOTOR_M2_TELEMETRY_H

#include "main.h"

#include <stdint.h>

#define MOTOR_M2_TELEMETRY_PERIOD_MS 100U

extern volatile uint32_t g_motor_m2_telemetry_sent;
extern volatile uint32_t g_motor_m2_telemetry_dropped;

void MotorM2Telemetry_Init(void);
void MotorM2Telemetry_Task(void);
void MotorM2Telemetry_OnTxComplete(UART_HandleTypeDef *uart);
void MotorM2Telemetry_OnUartError(UART_HandleTypeDef *uart);

#endif /* MOTOR_M2_TELEMETRY_H */
