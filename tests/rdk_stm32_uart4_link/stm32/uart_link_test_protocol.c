/**
  ******************************************************************************
  * @file    uart_link_test_protocol.c
  * @brief   RDK-STM32 UART4 诊断固定帧的 CRC、编解码和流重同步。
  ******************************************************************************
  */

#include "uart_link_test_protocol.h"

#include <string.h>

#define UART_LINK_TEST_HEADER_0 0xA5U
#define UART_LINK_TEST_HEADER_1 0x5AU

uint8_t UartLinkTest_Crc8(const uint8_t *data, size_t length)
{
  uint8_t crc = 0U;
  size_t index;
  uint8_t bit;

  for (index = 0U; index < length; ++index)
  {
    crc ^= data[index];
    for (bit = 0U; bit < 8U; ++bit)
    {
      if ((crc & 0x80U) != 0U)
      {
        crc = (uint8_t)((uint8_t)(crc << 1U) ^ 0x07U);
      }
      else
      {
        crc = (uint8_t)(crc << 1U);
      }
    }
  }
  return crc;
}

void UartLinkTest_EncodeFrame(
    uint8_t sequence,
    uint8_t command,
    const uint8_t payload[UART_LINK_TEST_PAYLOAD_LENGTH],
    uint8_t output[UART_LINK_TEST_FRAME_LENGTH])
{
  output[0] = UART_LINK_TEST_HEADER_0;
  output[1] = UART_LINK_TEST_HEADER_1;
  output[2] = sequence;
  output[3] = command;
  memcpy(&output[4], payload, UART_LINK_TEST_PAYLOAD_LENGTH);
  output[11] = UartLinkTest_Crc8(output, 11U);
}

bool UartLinkTest_DecodeFrame(
    const uint8_t input[UART_LINK_TEST_FRAME_LENGTH],
    UartLinkTestFrame *output)
{
  if ((input[0] != UART_LINK_TEST_HEADER_0) ||
      (input[1] != UART_LINK_TEST_HEADER_1))
  {
    return false;
  }
  if (UartLinkTest_Crc8(input, 11U) != input[11])
  {
    return false;
  }

  output->sequence = input[2];
  output->command = input[3];
  memcpy(output->payload, &input[4], UART_LINK_TEST_PAYLOAD_LENGTH);
  return true;
}

void UartLinkTest_ParserInit(UartLinkTestParser *parser)
{
  memset(parser->bytes, 0, sizeof(parser->bytes));
  parser->count = 0U;
  parser->rejected_candidates = 0U;
}

static void UartLinkTest_ParserResync(UartLinkTestParser *parser)
{
  size_t index;

  for (index = 1U; index + 1U < UART_LINK_TEST_FRAME_LENGTH; ++index)
  {
    if ((parser->bytes[index] == UART_LINK_TEST_HEADER_0) &&
        (parser->bytes[index + 1U] == UART_LINK_TEST_HEADER_1))
    {
      parser->count = UART_LINK_TEST_FRAME_LENGTH - index;
      memmove(parser->bytes, &parser->bytes[index], parser->count);
      return;
    }
  }

  if (parser->bytes[UART_LINK_TEST_FRAME_LENGTH - 1U] ==
      UART_LINK_TEST_HEADER_0)
  {
    parser->bytes[0] = UART_LINK_TEST_HEADER_0;
    parser->count = 1U;
  }
  else
  {
    parser->count = 0U;
  }
}

bool UartLinkTest_ParserFeed(
    UartLinkTestParser *parser,
    uint8_t byte,
    UartLinkTestFrame *output)
{
  if (parser->count == 0U)
  {
    if (byte == UART_LINK_TEST_HEADER_0)
    {
      parser->bytes[0] = byte;
      parser->count = 1U;
    }
    return false;
  }

  if (parser->count == 1U)
  {
    if (byte == UART_LINK_TEST_HEADER_1)
    {
      parser->bytes[1] = byte;
      parser->count = 2U;
    }
    else if (byte == UART_LINK_TEST_HEADER_0)
    {
      parser->bytes[0] = byte;
    }
    else
    {
      parser->count = 0U;
    }
    return false;
  }

  parser->bytes[parser->count] = byte;
  ++parser->count;
  if (parser->count < UART_LINK_TEST_FRAME_LENGTH)
  {
    return false;
  }

  if (UartLinkTest_DecodeFrame(parser->bytes, output))
  {
    parser->count = 0U;
    return true;
  }

  ++parser->rejected_candidates;
  UartLinkTest_ParserResync(parser);
  return false;
}
