/**
  ******************************************************************************
  * @file    uart_link_test_protocol.h
  * @brief   RDK-STM32 UART4 诊断测试使用的可移植固定帧协议。
  ******************************************************************************
  */

#ifndef UART_LINK_TEST_PROTOCOL_H
#define UART_LINK_TEST_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UART_LINK_TEST_FRAME_LENGTH    12U
#define UART_LINK_TEST_PAYLOAD_LENGTH   7U
#define UART_LINK_TEST_COMMAND_PING   0x70U
#define UART_LINK_TEST_COMMAND_PONG   0x71U

typedef struct
{
  uint8_t sequence;
  uint8_t command;
  uint8_t payload[UART_LINK_TEST_PAYLOAD_LENGTH];
} UartLinkTestFrame;

typedef struct
{
  uint8_t bytes[UART_LINK_TEST_FRAME_LENGTH];
  size_t count;
  uint32_t rejected_candidates;
} UartLinkTestParser;

uint8_t UartLinkTest_Crc8(const uint8_t *data, size_t length);

void UartLinkTest_EncodeFrame(
    uint8_t sequence,
    uint8_t command,
    const uint8_t payload[UART_LINK_TEST_PAYLOAD_LENGTH],
    uint8_t output[UART_LINK_TEST_FRAME_LENGTH]);

bool UartLinkTest_DecodeFrame(
    const uint8_t input[UART_LINK_TEST_FRAME_LENGTH],
    UartLinkTestFrame *output);

void UartLinkTest_ParserInit(UartLinkTestParser *parser);

bool UartLinkTest_ParserFeed(
    UartLinkTestParser *parser,
    uint8_t byte,
    UartLinkTestFrame *output);

#endif /* UART_LINK_TEST_PROTOCOL_H */
