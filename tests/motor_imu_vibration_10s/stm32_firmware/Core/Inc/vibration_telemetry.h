#ifndef VIBRATION_TELEMETRY_H
#define VIBRATION_TELEMETRY_H

#include "stm32f4xx_hal.h"

#include <stdint.h>

extern volatile uint32_t g_vibration_uart_error_count;
extern volatile uint32_t g_vibration_uart_drop_count;

void VibrationTelemetry_Init(void);
void VibrationTelemetry_Task(void);
void VibrationTelemetry_OnTxComplete(UART_HandleTypeDef *uart);
void VibrationTelemetry_OnUartError(UART_HandleTypeDef *uart);

#endif
