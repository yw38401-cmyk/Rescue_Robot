#ifndef MOTOR_S_CURVE_TELEMETRY_H
#define MOTOR_S_CURVE_TELEMETRY_H

#include "main.h"

#define MOTOR_S_CURVE_TELEMETRY_PERIOD_MS 100U

void MotorSCurveTelemetry_Init(void);
void MotorSCurveTelemetry_Task(void);
void MotorSCurveTelemetry_OnTxComplete(UART_HandleTypeDef *uart);
void MotorSCurveTelemetry_OnUartError(UART_HandleTypeDef *uart);

#endif
