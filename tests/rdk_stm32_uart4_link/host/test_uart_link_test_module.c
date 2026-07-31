#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "uart_link_test.h"
#include "uart_link_test_protocol.h"
#include "usart.h"

uint8_t mock_uart4_instance;
UART_HandleTypeDef huart4 = {UART4};

static uint8_t *pending_rx_byte;
static uint8_t transmitted[UART_LINK_TEST_FRAME_LENGTH];
static unsigned int transmit_count;

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart,
                                     uint8_t *data,
                                     uint16_t length)
{
  assert(uart == &huart4);
  assert(length == 1U);
  pending_rx_byte = data;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,
                                      uint8_t *data,
                                      uint16_t length)
{
  assert(uart == &huart4);
  assert(length == UART_LINK_TEST_FRAME_LENGTH);
  memcpy(transmitted, data, length);
  ++transmit_count;
  return HAL_OK;
}

static void InjectByte(uint8_t value)
{
  assert(pending_rx_byte != NULL);
  *pending_rx_byte = value;
  UartLinkTest_OnRxComplete(&huart4);
}

int main(void)
{
  static const uint8_t payload[UART_LINK_TEST_PAYLOAD_LENGTH] =
      {'R', 'D', 'K', 'X', '5', '!', '!'};
  uint8_t ping[UART_LINK_TEST_FRAME_LENGTH];
  UartLinkTestFrame pong;
  size_t index;

  assert(UartLinkTest_Init() == HAL_OK);
  assert(pending_rx_byte != NULL);

  UartLinkTest_EncodeFrame(7U,
                          UART_LINK_TEST_COMMAND_PING,
                          payload,
                          ping);
  for (index = 0U; index < sizeof(ping); ++index)
  {
    InjectByte(ping[index]);
  }

  UartLinkTest_Task();
  assert(g_uart_link_test_valid_ping_count == 1U);
  assert(g_uart_link_test_crc_or_frame_error_count == 0U);
  assert(g_uart_link_test_rx_overflow_count == 0U);
  assert(g_uart_link_test_uart_error_count == 0U);
  assert(g_uart_link_test_tx_drop_count == 0U);
  assert(transmit_count == 1U);
  assert(UartLinkTest_DecodeFrame(transmitted, &pong));
  assert(pong.sequence == 7U);
  assert(pong.command == UART_LINK_TEST_COMMAND_PONG);
  assert(memcmp(pong.payload, payload, sizeof(payload)) == 0);

  UartLinkTest_OnTxComplete(&huart4);
  UartLinkTest_OnUartError(&huart4);
  UartLinkTest_Task();
  assert(g_uart_link_test_uart_error_count == 1U);

  puts("UART link test HAL module checks passed.");
  return 0;
}
