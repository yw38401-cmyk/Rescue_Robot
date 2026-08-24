#ifndef SPEED_PID_TELEMETRY_H
#define SPEED_PID_TELEMETRY_H

#include "stm32f4xx_hal.h"

void SpeedPidTelemetry_Init(void);
void SpeedPidTelemetry_Task(void);
void SpeedPidTelemetry_OnTxComplete(UART_HandleTypeDef *uart);
void SpeedPidTelemetry_OnUartError(UART_HandleTypeDef *uart);

#endif
