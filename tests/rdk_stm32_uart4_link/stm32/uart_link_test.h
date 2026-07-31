/**
  ******************************************************************************
  * @file    uart_link_test.h
  * @brief   UART4 PING/PONG 诊断模块；不得用于正式比赛运动控制。
  ******************************************************************************
  */

#ifndef UART_LINK_TEST_H
#define UART_LINK_TEST_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

extern volatile uint32_t g_uart_link_test_valid_ping_count;
extern volatile uint32_t g_uart_link_test_crc_or_frame_error_count;
extern volatile uint32_t g_uart_link_test_rx_overflow_count;
extern volatile uint32_t g_uart_link_test_uart_error_count;
extern volatile uint32_t g_uart_link_test_tx_drop_count;

HAL_StatusTypeDef UartLinkTest_Init(void);
void UartLinkTest_Task(void);
void UartLinkTest_OnRxComplete(UART_HandleTypeDef *uart);
void UartLinkTest_OnTxComplete(UART_HandleTypeDef *uart);
void UartLinkTest_OnUartError(UART_HandleTypeDef *uart);

#endif /* UART_LINK_TEST_H */
