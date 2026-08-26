#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "rdk_v1_link.h"
#include "usart.h"

uint32_t mock_uart4_instance;
UART_HandleTypeDef huart4 = {UART4};
static uint32_t mock_tick;

uint32_t HAL_GetTick(void) { return mock_tick; }
uint32_t HAL_GetUIDw0(void) { return 0x12345678U; }
uint32_t HAL_GetUIDw1(void) { return 0xABCDEF01U; }
uint32_t HAL_GetUIDw2(void) { return 0x2468ACE0U; }

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart,
                                     uint8_t *data,
                                     uint16_t length)
{
  (void)uart; (void)data; (void)length;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,
                                      uint8_t *data,
                                      uint16_t length)
{
  (void)uart; (void)data; (void)length;
  return HAL_OK;
}

static uint16_t Crc16(const uint8_t *data, uint16_t length)
{
  uint16_t crc = 0xFFFFU;
  uint16_t index;
  for (index = 0U; index < length; ++index)
  {
    uint8_t bit;
    crc ^= (uint16_t)data[index] << 8;
    for (bit = 0U; bit < 8U; ++bit)
    {
      crc = ((crc & 0x8000U) != 0U) ?
          (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static void PutU16(uint8_t *data, uint16_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8);
}

static void BuildFrame(uint8_t *frame, uint8_t id, const uint8_t *payload)
{
  uint16_t crc;
  memset(frame, 0, 16U);
  frame[0] = 0xA5U;
  frame[1] = 0x5AU;
  frame[2] = 0x01U;
  frame[4] = id;
  frame[5] = 8U;
  memcpy(&frame[6], payload, 8U);
  crc = Crc16(frame, 14U);
  PutU16(&frame[14], crc);
}

static void Inject(const uint8_t *frame)
{
  unsigned int index;
  for (index = 0U; index < 16U; ++index)
  {
    RdkV1Link_TestInjectByte(frame[index]);
  }
  RdkV1Link_Task();
}

static void SetLocalStatus(void)
{
  RdkV1LocalStatus status;
  memset(&status, 0, sizeof(status));
  status.alliance = ROBOT_ALLIANCE_RED;
  status.selection_epoch = 1U;
  status.start_epoch = 1U;
  RdkV1Link_SetLocalStatus(&status);
}

static void CompleteHandshake(uint8_t *frame, uint8_t *payload)
{
  memset(payload, 0, 8U);
  PutU16(&payload[4], 7U);
  payload[6] = 1U;
  BuildFrame(frame, 0x01U, payload);
  Inject(frame);
  assert(RdkV1Link_IsHeartbeatReady());

  memset(payload, 0, 8U);
  PutU16(payload, 7U);
  payload[2] = 1U;
  payload[3] = 1U;
  payload[4] = 1U;
  BuildFrame(frame, 0x02U, payload);
  Inject(frame);
  assert(RdkV1Link_IsTeamConfirmed(ROBOT_ALLIANCE_RED, 1U));

  memset(payload, 0, 8U);
  PutU16(payload, 7U);
  payload[2] = 1U;
  payload[3] = 1U;
  payload[4] = 1U;
  BuildFrame(frame, 0x03U, payload);
  Inject(frame);
  assert(RdkV1Link_IsStartAcknowledged(ROBOT_ALLIANCE_RED, 1U));
}

int main(void)
{
  uint8_t frame[16];
  uint8_t payload[8];
  RdkV1MotionCommand command;

  /* heartbeat状态3表示网关处于remote模式，不需要实体按钮门。 */
  mock_tick = 0U;
  assert(RdkV1Link_Init());
  SetLocalStatus();
  memset(payload, 0, sizeof(payload));
  PutU16(&payload[4], 7U);
  payload[6] = 3U;
  BuildFrame(frame, 0x01U, payload);
  Inject(frame);
  assert(RdkV1Link_IsRemoteControlReady());

  mock_tick = 0U;
  assert(RdkV1Link_Init());
  SetLocalStatus();
  memset(payload, 0, sizeof(payload));
  PutU16(&payload[4], 7U);
  payload[6] = 1U;
  BuildFrame(frame, 0x01U, payload);
  frame[14] ^= 1U;
  Inject(frame);
  assert(!RdkV1Link_IsHeartbeatReady());

  mock_tick = 0U;
  assert(RdkV1Link_Init());
  SetLocalStatus();
  CompleteHandshake(frame, payload);
  RdkV1Link_SetMotionArmed(true);
  memset(payload, 0, 8U);
  PutU16(payload, 200U);
  PutU16(&payload[2], 100U);
  BuildFrame(frame, 0x10U, payload);
  Inject(frame);
  assert(RdkV1Link_GetMotionCommand(&command));
  assert(command.kind == RDK_V1_MOTION_VELOCITY);
  assert(command.linear_mm_s == 200);
  assert(command.angular_ddeg_s == 100);

  memset(payload, 0, 8U);
  PutU16(payload, 3000U);
  BuildFrame(frame, 0x10U, payload);
  Inject(frame);
  assert(RdkV1Link_GetMotionCommand(&command));
  assert(command.linear_mm_s == 3000);

  mock_tick = 201U;
  RdkV1Link_Task();
  assert(RdkV1Link_GetFault() == RDK_V1_FAULT_MOTION_TIMEOUT);

  /* remote命令流短暂中断只生成零速死手停车，不永久锁死。 */
  mock_tick = 0U;
  assert(RdkV1Link_Init());
  SetLocalStatus();
  memset(payload, 0, sizeof(payload));
  PutU16(&payload[4], 7U);
  payload[6] = 3U;
  BuildFrame(frame, 0x01U, payload);
  Inject(frame);
  RdkV1Link_SetMotionArmed(true);
  memset(payload, 0, sizeof(payload));
  PutU16(payload, 100U);
  BuildFrame(frame, 0x10U, payload);
  Inject(frame);
  assert(RdkV1Link_GetMotionCommand(&command));
  assert(command.linear_mm_s == 100);
  mock_tick = 300U;
  memset(payload, 0, sizeof(payload));
  PutU16(&payload[4], 7U);
  payload[6] = 3U;
  BuildFrame(frame, 0x01U, payload);
  Inject(frame);
  mock_tick = 501U;
  RdkV1Link_Task();
  assert(RdkV1Link_GetFault() == RDK_V1_FAULT_NONE);
  assert(RdkV1Link_GetMotionCommand(&command));
  assert(command.kind == RDK_V1_MOTION_VELOCITY);
  assert(command.linear_mm_s == 0);
  assert(command.angular_ddeg_s == 0);

  /* remote心跳短断立即回零，但不产生0x0002永久锁死；恢复后可重新许可。 */
  mock_tick = 0U;
  assert(RdkV1Link_Init());
  SetLocalStatus();
  memset(payload, 0, sizeof(payload));
  PutU16(&payload[4], 7U);
  payload[6] = 3U;
  BuildFrame(frame, 0x01U, payload);
  Inject(frame);
  RdkV1Link_SetMotionArmed(true);
  memset(payload, 0, sizeof(payload));
  PutU16(payload, 100U);
  BuildFrame(frame, 0x10U, payload);
  Inject(frame);
  assert(RdkV1Link_GetMotionCommand(&command));
  mock_tick = 401U;
  RdkV1Link_Task();
  assert(RdkV1Link_GetFault() == RDK_V1_FAULT_NONE);
  assert(!RdkV1Link_IsRemoteControlReady());
  assert(RdkV1Link_GetMotionCommand(&command));
  assert(command.linear_mm_s == 0 && command.angular_ddeg_s == 0);
  mock_tick = 402U;
  memset(payload, 0, sizeof(payload));
  PutU16(&payload[4], 7U);
  payload[6] = 3U;
  BuildFrame(frame, 0x01U, payload);
  Inject(frame);
  assert(RdkV1Link_IsRemoteControlReady());

  /* remote网关重启同样先停车再恢复，不把boot变化写成0x0002。 */
  RdkV1Link_SetMotionArmed(true);
  memset(payload, 0, sizeof(payload));
  PutU16(payload, 100U);
  BuildFrame(frame, 0x10U, payload);
  Inject(frame);
  assert(RdkV1Link_GetMotionCommand(&command));
  mock_tick = 403U;
  memset(payload, 0, sizeof(payload));
  PutU16(&payload[4], 8U);
  payload[6] = 3U;
  BuildFrame(frame, 0x01U, payload);
  Inject(frame);
  assert(RdkV1Link_GetFault() == RDK_V1_FAULT_NONE);
  assert(RdkV1Link_IsRemoteControlReady());
  assert(RdkV1Link_GetMotionCommand(&command));
  assert(command.linear_mm_s == 0 && command.angular_ddeg_s == 0);

  /* 完整链路必须接受实测300 mm/s倒车值。 */
  RdkV1Link_SetMotionArmed(true);
  memset(payload, 0, sizeof(payload));
  PutU16(payload, (uint16_t)(int16_t)-300);
  BuildFrame(frame, 0x10U, payload);
  Inject(frame);
  assert(RdkV1Link_GetMotionCommand(&command));
  assert(command.linear_mm_s == -300);

  mock_tick = 0U;
  assert(RdkV1Link_Init());
  SetLocalStatus();
  CompleteHandshake(frame, payload);
  RdkV1Link_SetMotionArmed(true);
  mock_tick = 401U;
  RdkV1Link_Task();
  assert(RdkV1Link_GetFault() == RDK_V1_FAULT_HEARTBEAT_TIMEOUT);

  puts("rdk_v1_link host tests passed");
  return 0;
}
