#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "rdk_v1_active_link.h"
#include "usart.h"

GPIO_TypeDef mock_gpio_a = {1U, 0U};
GPIO_TypeDef mock_gpio_b = {2U, 0U};
GPIO_TypeDef mock_gpio_c = {3U, 0U};
UART_HandleTypeDef huart4 = {UART4};
static uint32_t tick;

uint32_t HAL_GetTick(void) { return tick; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart,
                                     uint8_t *data,
                                     uint16_t length)
{
  (void)uart;
  (void)data;
  (void)length;
  return HAL_OK;
}

static uint16_t Crc(const uint8_t *bytes, uint8_t length)
{
  uint16_t crc = 0xFFFFU;
  uint8_t index;
  for (index = 0U; index < length; ++index)
  {
    uint8_t bit;
    crc ^= (uint16_t)bytes[index] << 8;
    for (bit = 0U; bit < 8U; ++bit)
    {
      crc = (crc & 0x8000U) != 0U ?
          (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static void BuildFrame(uint8_t *frame, uint8_t sequence, uint8_t message_id,
                       const uint8_t payload[8])
{
  uint16_t crc;
  memset(frame, 0, 16U);
  frame[0] = 0xA5U;
  frame[1] = 0x5AU;
  frame[2] = 0x01U;
  frame[3] = sequence;
  frame[4] = message_id;
  frame[5] = 8U;
  memcpy(&frame[6], payload, 8U);
  crc = Crc(frame, 14U);
  frame[14] = (uint8_t)crc;
  frame[15] = (uint8_t)(crc >> 8);
}

static void Inject(const uint8_t *bytes, uint8_t length)
{
  uint8_t index;
  for (index = 0U; index < length; ++index)
  {
    RdkV1ActiveLink_TestInjectByte(bytes[index]);
  }
  RdkV1ActiveLink_Task();
}

static void SendHeartbeat(uint16_t boot_id)
{
  uint8_t payload[8] = {0};
  uint8_t frame[16];
  payload[4] = (uint8_t)boot_id;
  payload[5] = (uint8_t)(boot_id >> 8);
  payload[6] = 2U;
  BuildFrame(frame, 1U, 0x01U, payload);
  Inject(frame, 16U);
}

static void SendVelocity(int16_t linear, int16_t angular)
{
  uint8_t payload[8] = {0};
  uint8_t frame[16];
  payload[0] = (uint8_t)linear;
  payload[1] = (uint8_t)((uint16_t)linear >> 8);
  payload[2] = (uint8_t)angular;
  payload[3] = (uint8_t)((uint16_t)angular >> 8);
  BuildFrame(frame, 2U, 0x10U, payload);
  Inject(frame, 16U);
}

static void SendDistance(uint16_t motion_id, uint16_t distance_mm,
                         uint16_t maximum_speed_mm_s)
{
  uint8_t payload[8] = {0};
  uint8_t frame[16];
  payload[0] = (uint8_t)motion_id;
  payload[1] = (uint8_t)(motion_id >> 8);
  payload[2] = (uint8_t)distance_mm;
  payload[3] = (uint8_t)(distance_mm >> 8);
  payload[4] = (uint8_t)maximum_speed_mm_s;
  payload[5] = (uint8_t)(maximum_speed_mm_s >> 8);
  BuildFrame(frame, 3U, 0x13U, payload);
  Inject(frame, 16U);
}

static void Reset(void)
{
  tick = 100U;
  assert(RdkV1ActiveLink_Init());
}

static void TestValidFramesAndTimeouts(void)
{
  int16_t linear;
  int16_t angular;
  Reset();
  SendHeartbeat(0x1234U);
  SendVelocity(80, -20);
  assert(RdkV1ActiveLink_IsReady());
  RdkV1ActiveLink_SetMotionArmed(true);
  assert(RdkV1ActiveLink_GetCommand(&linear, &angular));
  assert(linear == 80 && angular == -20);
  SendVelocity(300, 0);
  assert(RdkV1ActiveLink_GetCommand(&linear, &angular));
  assert(linear == 300 && angular == 0);
  SendVelocity(200, 400);
  assert(RdkV1ActiveLink_GetCommand(&linear, &angular));
  assert(linear == 200 && angular == 400);
  SendVelocity(-150, -400);
  assert(RdkV1ActiveLink_GetCommand(&linear, &angular));
  assert(linear == -150 && angular == -400);
  tick += RDK_V1_MOTION_TIMEOUT_MS + 1U;
  RdkV1ActiveLink_Task();
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_MOTION_TIMEOUT);
  assert(g_rdk_v1_linear_mm_s == 0);
}

static void TestHeartbeatTimeoutAndBootChange(void)
{
  Reset();
  SendHeartbeat(7U);
  SendVelocity(0, 0);
  RdkV1ActiveLink_SetMotionArmed(true);
  tick += RDK_V1_HEARTBEAT_TIMEOUT_MS + 1U;
  SendVelocity(0, 0);
  RdkV1ActiveLink_Task();
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_HEARTBEAT_TIMEOUT);

  Reset();
  SendHeartbeat(7U);
  SendVelocity(0, 0);
  RdkV1ActiveLink_SetMotionArmed(true);
  SendHeartbeat(8U);
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_BOOT_CHANGED);
}

static void TestIllegalMotionAndResync(void)
{
  uint8_t junk[3] = {0x00U, 0xA5U, 0x00U};
  Reset();
  Inject(junk, 3U);
  SendHeartbeat(9U);
  SendVelocity(0, 0);
  RdkV1ActiveLink_SetMotionArmed(true);
  SendVelocity(301, 0);
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_ILLEGAL_MOTION);

  Reset();
  SendHeartbeat(9U);
  SendVelocity(0, 0);
  RdkV1ActiveLink_SetMotionArmed(true);
  SendVelocity(-151, 0);
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_ILLEGAL_MOTION);

  Reset();
  SendHeartbeat(7U);
  SendVelocity(0, 0);
  RdkV1ActiveLink_SetMotionArmed(true);
  SendVelocity(200, 401);
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_ILLEGAL_MOTION);
  assert(g_rdk_v1_invalid_frame_count > 0U);
}

static void TestEmergencyStop(void)
{
  uint8_t payload[8] = {0};
  uint8_t frame[16];
  Reset();
  BuildFrame(frame, 3U, 0x1FU, payload);
  Inject(frame, 16U);
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_EMERGENCY_STOP);
}

static void TestDistanceCommandAndDuplicateSemantics(void)
{
  uint16_t motion_id;
  uint16_t distance_mm;
  uint16_t maximum_speed_mm_s;

  Reset();
  SendHeartbeat(10U);
  SendVelocity(0, 0);
  RdkV1ActiveLink_SetMotionArmed(true);
  SendDistance(27U, 4000U, 300U);
  assert(g_rdk_v1_motion_kind == RDK_V1_MOTION_DISTANCE);
  assert(RdkV1ActiveLink_GetDistanceCommand(
      &motion_id, &distance_mm, &maximum_speed_mm_s));
  assert(motion_id == 27U);
  assert(distance_mm == 4000U);
  assert(maximum_speed_mm_s == 300U);

  tick += 100U;
  SendDistance(27U, 4000U, 300U);
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_NONE);
  assert(RdkV1ActiveLink_GetDistanceCommand(
      &motion_id, &distance_mm, &maximum_speed_mm_s));

  /* 普通零速度是唯一允许的非故障取消路径。 */
  SendVelocity(0, 0);
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_NONE);
  assert(g_rdk_v1_motion_kind == RDK_V1_MOTION_NONE);
  assert(!RdkV1ActiveLink_GetDistanceCommand(
      &motion_id, &distance_mm, &maximum_speed_mm_s));
  SendDistance(27U, 4000U, 300U);
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_ILLEGAL_MOTION);

  Reset();
  SendHeartbeat(10U);
  SendVelocity(0, 0);
  RdkV1ActiveLink_SetMotionArmed(true);
  SendDistance(28U, 4000U, 300U);
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_NONE);

  /* 同一动作编号修改参数不能把编码器起点重新清零。 */
  SendDistance(28U, 3999U, 300U);
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_ILLEGAL_MOTION);

  Reset();
  SendHeartbeat(11U);
  SendVelocity(0, 0);
  RdkV1ActiveLink_SetMotionArmed(true);
  SendDistance(0U, 4000U, 300U);
  assert(g_rdk_v1_fault == RDK_V1_LINK_FAULT_ILLEGAL_MOTION);
}

int main(void)
{
  TestValidFramesAndTimeouts();
  TestHeartbeatTimeoutAndBootChange();
  TestIllegalMotionAndResync();
  TestEmergencyStop();
  TestDistanceCommandAndDuplicateSemantics();
  puts("rdk v1 active link tests passed");
  return 0;
}
