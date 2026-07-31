/**
  ******************************************************************************
  * @file    uart_link_test.c
  * @brief   UART4 中断收字节、主循环验帧并异步回复 PONG。
  *
  * 中断回调只做字节入队、状态置位和重新挂接单字节接收，不做 CRC、
  * 阻塞发送、延时或日志。帧解析与回复调度全部在主循环任务中完成。
  ******************************************************************************
  */

#include "uart_link_test.h"

#include "uart_link_test_protocol.h"
#include "usart.h"

#define UART_LINK_TEST_RX_QUEUE_SIZE 64U

volatile uint32_t g_uart_link_test_valid_ping_count = 0U;
volatile uint32_t g_uart_link_test_crc_or_frame_error_count = 0U;
volatile uint32_t g_uart_link_test_rx_overflow_count = 0U;
volatile uint32_t g_uart_link_test_uart_error_count = 0U;
volatile uint32_t g_uart_link_test_tx_drop_count = 0U;

static uint8_t rx_interrupt_byte;
static volatile uint8_t rx_queue[UART_LINK_TEST_RX_QUEUE_SIZE];
static volatile uint8_t rx_write_index;
static volatile uint8_t rx_read_index;
static volatile bool rx_restart_requested;
static volatile bool tx_busy;
static uint8_t tx_frame[UART_LINK_TEST_FRAME_LENGTH];
static UartLinkTestParser parser;

static HAL_StatusTypeDef UartLinkTest_StartReceive(void)
{
  return HAL_UART_Receive_IT(&huart4, &rx_interrupt_byte, 1U);
}

HAL_StatusTypeDef UartLinkTest_Init(void)
{
  if (huart4.Instance != UART4)
  {
    return HAL_ERROR;
  }

  rx_write_index = 0U;
  rx_read_index = 0U;
  rx_restart_requested = false;
  tx_busy = false;
  g_uart_link_test_valid_ping_count = 0U;
  g_uart_link_test_crc_or_frame_error_count = 0U;
  g_uart_link_test_rx_overflow_count = 0U;
  g_uart_link_test_uart_error_count = 0U;
  g_uart_link_test_tx_drop_count = 0U;
  UartLinkTest_ParserInit(&parser);
  return UartLinkTest_StartReceive();
}

static bool UartLinkTest_DequeueByte(uint8_t *value)
{
  if (rx_read_index == rx_write_index)
  {
    return false;
  }

  *value = rx_queue[rx_read_index];
  rx_read_index =
      (uint8_t)((rx_read_index + 1U) % UART_LINK_TEST_RX_QUEUE_SIZE);
  return true;
}

static void UartLinkTest_ReplyToPing(const UartLinkTestFrame *ping)
{
  if (tx_busy)
  {
    ++g_uart_link_test_tx_drop_count;
    return;
  }

  UartLinkTest_EncodeFrame(ping->sequence,
                          UART_LINK_TEST_COMMAND_PONG,
                          ping->payload,
                          tx_frame);
  tx_busy = true;
  if (HAL_UART_Transmit_IT(&huart4,
                           tx_frame,
                           UART_LINK_TEST_FRAME_LENGTH) != HAL_OK)
  {
    tx_busy = false;
    ++g_uart_link_test_tx_drop_count;
  }
}

void UartLinkTest_Task(void)
{
  uint8_t byte;
  UartLinkTestFrame frame;
  uint32_t rejected_before;

  if (rx_restart_requested)
  {
    rx_restart_requested = false;
    if (UartLinkTest_StartReceive() != HAL_OK)
    {
      rx_restart_requested = true;
    }
  }

  while (UartLinkTest_DequeueByte(&byte))
  {
    rejected_before = parser.rejected_candidates;
    if (UartLinkTest_ParserFeed(&parser, byte, &frame))
    {
      if (frame.command == UART_LINK_TEST_COMMAND_PING)
      {
        ++g_uart_link_test_valid_ping_count;
        UartLinkTest_ReplyToPing(&frame);
      }
      else
      {
        ++g_uart_link_test_crc_or_frame_error_count;
      }
    }
    if (parser.rejected_candidates != rejected_before)
    {
      ++g_uart_link_test_crc_or_frame_error_count;
    }
  }
}

void UartLinkTest_OnRxComplete(UART_HandleTypeDef *uart)
{
  uint8_t next_write_index;

  if (uart->Instance != UART4)
  {
    return;
  }

  next_write_index =
      (uint8_t)((rx_write_index + 1U) % UART_LINK_TEST_RX_QUEUE_SIZE);
  if (next_write_index == rx_read_index)
  {
    ++g_uart_link_test_rx_overflow_count;
  }
  else
  {
    rx_queue[rx_write_index] = rx_interrupt_byte;
    rx_write_index = next_write_index;
  }

  if (UartLinkTest_StartReceive() != HAL_OK)
  {
    rx_restart_requested = true;
  }
}

void UartLinkTest_OnTxComplete(UART_HandleTypeDef *uart)
{
  if (uart->Instance == UART4)
  {
    tx_busy = false;
  }
}

void UartLinkTest_OnUartError(UART_HandleTypeDef *uart)
{
  if (uart->Instance == UART4)
  {
    ++g_uart_link_test_uart_error_count;
    rx_restart_requested = true;
  }
}
