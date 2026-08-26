#ifndef MOTOR_FOUR_WHEEL_TELEMETRY_H
#define MOTOR_FOUR_WHEEL_TELEMETRY_H

#include "main.h"

#include <stdint.h>

#define MOTOR_FOUR_TELEMETRY_PERIOD_MS 100U

void MotorFourTelemetry_Init(void);
void MotorFourTelemetry_Task(void);
void MotorFourTelemetry_OnTxComplete(UART_HandleTypeDef *uart);
void MotorFourTelemetry_OnUartError(UART_HandleTypeDef *uart);

#endif
