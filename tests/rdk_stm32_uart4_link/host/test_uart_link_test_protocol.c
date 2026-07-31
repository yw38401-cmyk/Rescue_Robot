#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "uart_link_test_protocol.h"

static void TestCrcCheckValue(void)
{
  static const uint8_t input[] = "123456789";
  assert(UartLinkTest_Crc8(input, sizeof(input) - 1U) == 0xF4U);
}

static void TestRoundTrip(void)
{
  static const uint8_t payload[UART_LINK_TEST_PAYLOAD_LENGTH] =
      {'R', 'D', 'K', 'X', '5', '!', '!'};
  uint8_t encoded[UART_LINK_TEST_FRAME_LENGTH];
  UartLinkTestFrame decoded;

  UartLinkTest_EncodeFrame(42U,
                          UART_LINK_TEST_COMMAND_PING,
                          payload,
                          encoded);
  assert(UartLinkTest_DecodeFrame(encoded, &decoded));
  assert(decoded.sequence == 42U);
  assert(decoded.command == UART_LINK_TEST_COMMAND_PING);
  assert(memcmp(decoded.payload, payload, sizeof(payload)) == 0);
}

static void TestParserRecovery(void)
{
  static const uint8_t bad_payload[UART_LINK_TEST_PAYLOAD_LENGTH] =
      {'B', 'A', 'D', 'F', 'R', 'A', 'M'};
  static const uint8_t good_payload[UART_LINK_TEST_PAYLOAD_LENGTH] =
      {'G', 'O', 'O', 'D', 'F', 'R', 'M'};
  uint8_t bad[UART_LINK_TEST_FRAME_LENGTH];
  uint8_t good[UART_LINK_TEST_FRAME_LENGTH];
  UartLinkTestParser parser;
  UartLinkTestFrame decoded;
  size_t index;
  bool received = false;

  UartLinkTest_EncodeFrame(1U,
                          UART_LINK_TEST_COMMAND_PING,
                          bad_payload,
                          bad);
  UartLinkTest_EncodeFrame(2U,
                          UART_LINK_TEST_COMMAND_PING,
                          good_payload,
                          good);
  bad[11] ^= 0xFFU;

  UartLinkTest_ParserInit(&parser);
  (void)UartLinkTest_ParserFeed(&parser, 0x00U, &decoded);
  (void)UartLinkTest_ParserFeed(&parser, 0x99U, &decoded);
  for (index = 0U; index < sizeof(bad); ++index)
  {
    (void)UartLinkTest_ParserFeed(&parser, bad[index], &decoded);
  }
  for (index = 0U; index < sizeof(good); ++index)
  {
    if (UartLinkTest_ParserFeed(&parser, good[index], &decoded))
    {
      received = true;
    }
  }

  assert(received);
  assert(decoded.sequence == 2U);
  assert(memcmp(decoded.payload, good_payload, sizeof(good_payload)) == 0);
  assert(parser.rejected_candidates >= 1U);
}

int main(void)
{
  TestCrcCheckValue();
  TestRoundTrip();
  TestParserRecovery();
  puts("UART link test C protocol checks passed.");
  return 0;
}
