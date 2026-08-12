#ifndef MOTOR_M1_TELEMETRY_H
#define MOTOR_M1_TELEMETRY_H

#include "main.h"

#include <stdint.h>

#define MOTOR_M1_TELEMETRY_PERIOD_MS 100U

extern volatile uint32_t g_motor_m1_telemetry_sent;
extern volatile uint32_t g_motor_m1_telemetry_dropped;

void MotorM1Telemetry_Init(void);
void MotorM1Telemetry_Task(void);
void MotorM1Telemetry_OnTxComplete(UART_HandleTypeDef *uart);
void MotorM1Telemetry_OnUartError(UART_HandleTypeDef *uart);

#endif /* MOTOR_M1_TELEMETRY_H */
