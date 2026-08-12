#ifndef MOTOR_M1_M2_TELEMETRY_H
#define MOTOR_M1_M2_TELEMETRY_H

#include "main.h"

#include <stdint.h>

#define MOTOR_PAIR_TELEMETRY_PERIOD_MS 100U

extern volatile uint32_t g_motor_pair_telemetry_sent;
extern volatile uint32_t g_motor_pair_telemetry_dropped;

void MotorPairTelemetry_Init(void);
void MotorPairTelemetry_Task(void);
void MotorPairTelemetry_OnTxComplete(UART_HandleTypeDef *uart);
void MotorPairTelemetry_OnUartError(UART_HandleTypeDef *uart);

#endif
