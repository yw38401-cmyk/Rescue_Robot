#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "rdk_v1_link.h"
#include "usbd_cdc_if.h"
#include "usart.h"

uint32_t mock_uart4_instance;
UART_HandleTypeDef huart4 = {UART4};
static uint32_t mock_tick;
static uint32_t mock_tick_step;
static uint8_t last_tx_frame[16];
static uint32_t tx_frame_count;

uint32_t HAL_GetTick(void)
{
  uint32_t value = mock_tick;
  mock_tick += mock_tick_step;
  return value;
}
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
  assert(length == sizeof(last_tx_frame));
  memcpy(last_tx_frame, data, sizeof(last_tx_frame));
  ++tx_frame_count;
  RdkV1Link_OnTxComplete(uart);
  return HAL_OK;
}

uint8_t CDC_Transmit_FS(uint8_t *data, uint16_t length)
{
  assert(length == sizeof(last_tx_frame));
  memcpy(last_tx_frame, data, sizeof(last_tx_frame));
  ++tx_frame_count;
  RdkV1Link_OnUsbTxComplete();
  return USBD_OK;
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
  RdkV1ActuatorCommand actuator_command;
  RdkV1Odometry odometry;

  /* 50 ms周期必须发布协议规定的0x84有符号轮速和角速度。 */
  mock_tick = 0U;
  tx_frame_count = 0U;
  assert(RdkV1Link_Init());
  memset(&odometry, 0, sizeof(odometry));
  odometry.left_speed_mm_s = -123;
  odometry.right_speed_mm_s = 234;
  odometry.yaw_rate_ddeg_s = -45;
  odometry.sample_sequence = 7U;
  RdkV1Link_SetOdometry(&odometry);
  mock_tick = 50U;
  RdkV1Link_Task();
  assert(tx_frame_count == 1U);
  assert(last_tx_frame[4] == 0x84U);
  assert((int16_t)(last_tx_frame[6] | (last_tx_frame[7] << 8)) == -123);
  assert((int16_t)(last_tx_frame[8] | (last_tx_frame[9] << 8)) == 234);
  assert((int16_t)(last_tx_frame[10] | (last_tx_frame[11] << 8)) == -45);
  assert((uint16_t)(last_tx_frame[12] | (last_tx_frame[13] << 8)) == 7U);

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

  /*
   * 回归：任务先读取now，解析心跳时刚好跨过1 ms。旧实现会用100-101
   * 发生uint32_t下溢并立即误报心跳超时；解析后刷新now必须保持许可。
   */
  mock_tick = 0U;
  mock_tick_step = 0U;
  assert(RdkV1Link_Init());
  SetLocalStatus();
  memset(payload, 0, sizeof(payload));
  PutU16(&payload[4], 7U);
  payload[6] = 3U;
  BuildFrame(frame, 0x01U, payload);
  mock_tick = 100U;
  mock_tick_step = 1U;
  Inject(frame);
  mock_tick_step = 0U;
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

  /* 原地差速使用独立0x14语义；-1右转，800 mm/s对应已测80档。 */
  memset(payload, 0, 8U);
  payload[0] = (uint8_t)(int8_t)-1;
  PutU16(&payload[2], 800U);
  BuildFrame(frame, 0x14U, payload);
  Inject(frame);
  assert(RdkV1Link_GetMotionCommand(&command));
  assert(command.kind == RDK_V1_MOTION_PIVOT);
  assert(command.pivot_direction == -1);
  assert(command.pivot_wheel_speed_mm_s == 800U);

  /* 停车且已许可时接收两路保守标定范围内的语义角度命令。 */
  memset(payload, 0, 8U);
  payload[0] = 1U;
  payload[1] = 1U;
  PutU16(&payload[2], 1350U);
  PutU16(&payload[4], 100U);
  BuildFrame(frame, 0x11U, payload);
  Inject(frame);
  assert(RdkV1Link_GetActuatorCommand(&actuator_command));
  assert(actuator_command.actuator_id == 1U);
  assert(actuator_command.control_mode == 1U);
  assert(actuator_command.target_ddeg == 1350);
  assert(actuator_command.maximum_rate_ddeg_s == 100U);

  /* 未许可时仍接受mode=0关闭命令，保证失联/退出能够撤销脉冲。 */
  RdkV1Link_SetMotionArmed(false);
  memset(payload, 0, 8U);
  payload[0] = 2U;
  BuildFrame(frame, 0x11U, payload);
  Inject(frame);
  assert(RdkV1Link_GetActuatorCommand(&actuator_command));
  assert(actuator_command.actuator_id == 2U);
  assert(actuator_command.control_mode == 0U);
  RdkV1Link_SetMotionArmed(true);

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

  /* 完整链路按用户要求接受最高800 mm/s倒车，801必须拒绝。 */
  RdkV1Link_SetMotionArmed(true);
  memset(payload, 0, sizeof(payload));
  PutU16(payload, (uint16_t)(int16_t)-800);
  BuildFrame(frame, 0x10U, payload);
  Inject(frame);
  assert(RdkV1Link_GetMotionCommand(&command));
  assert(command.linear_mm_s == -800);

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
