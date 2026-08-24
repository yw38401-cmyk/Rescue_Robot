#include "rdk_v1_active_link.h"

#include "usart.h"

#include <string.h>

#define RDK_V1_FRAME_LENGTH 16U
#define RDK_V1_PAYLOAD_MAX 8U
#define RDK_V1_RX_RING_LENGTH 64U
#define RDK_V1_SOF0 0xA5U
#define RDK_V1_SOF1 0x5AU
#define RDK_V1_VERSION 0x01U
#define RDK_V1_MSG_HEARTBEAT 0x01U
#define RDK_V1_MSG_VELOCITY 0x10U
#define RDK_V1_MSG_DISTANCE_MOVE 0x13U
#define RDK_V1_MSG_ESTOP 0x1FU

volatile uint32_t g_rdk_v1_valid_frame_count;
volatile uint32_t g_rdk_v1_invalid_frame_count;
volatile uint32_t g_rdk_v1_last_heartbeat_ms;
volatile uint32_t g_rdk_v1_last_motion_ms;
volatile int16_t g_rdk_v1_linear_mm_s;
volatile int16_t g_rdk_v1_angular_ddeg_s;
volatile RdkV1MotionKind g_rdk_v1_motion_kind;
volatile uint16_t g_rdk_v1_motion_id;
volatile uint16_t g_rdk_v1_distance_mm;
volatile uint16_t g_rdk_v1_distance_speed_mm_s;
volatile RdkV1LinkFault g_rdk_v1_fault;

static volatile uint8_t s_rx_ring[RDK_V1_RX_RING_LENGTH];
static volatile uint8_t s_rx_head;
static volatile uint8_t s_rx_tail;
static uint8_t s_uart_rx_byte;
static uint8_t s_candidate[RDK_V1_FRAME_LENGTH];
static uint8_t s_candidate_length;
static uint16_t s_rdk_boot_id;
static uint8_t s_rdk_state;
static bool s_have_heartbeat;
static bool s_have_motion;
static bool s_motion_armed;

static uint16_t ReadU16(const uint8_t *bytes)
{
  return (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

static int16_t ReadI16(const uint8_t *bytes)
{
  return (int16_t)ReadU16(bytes);
}

static uint16_t CalculateCrc(const uint8_t *bytes, uint8_t length)
{
  uint16_t crc = 0xFFFFU;
  uint8_t index;
  for (index = 0U; index < length; ++index)
  {
    uint8_t bit;
    crc ^= (uint16_t)bytes[index] << 8;
    for (bit = 0U; bit < 8U; ++bit)
    {
      if ((crc & 0x8000U) != 0U)
      {
        crc = (uint16_t)((crc << 1) ^ 0x1021U);
      }
      else
      {
        crc <<= 1;
      }
    }
  }
  return crc;
}

static void LockFault(RdkV1LinkFault fault)
{
  if (g_rdk_v1_fault == RDK_V1_LINK_FAULT_NONE)
  {
    g_rdk_v1_fault = fault;
  }
  g_rdk_v1_linear_mm_s = 0;
  g_rdk_v1_angular_ddeg_s = 0;
  g_rdk_v1_motion_kind = RDK_V1_MOTION_NONE;
  s_have_motion = false;
}

static bool ReservedBytesAreZero(const uint8_t *payload,
                                 uint8_t first,
                                 uint8_t last)
{
  uint8_t index;
  for (index = first; index <= last; ++index)
  {
    if (payload[index] != 0U) { return false; }
  }
  return true;
}

static bool ProcessHeartbeat(const uint8_t *payload, uint32_t now)
{
  uint16_t boot_id = ReadU16(&payload[4]);
  uint8_t rdk_state = payload[6];
  if ((boot_id == 0U) || (rdk_state > 4U)) { return false; }
  if (s_have_heartbeat && (boot_id != s_rdk_boot_id) && s_motion_armed)
  {
    LockFault(RDK_V1_LINK_FAULT_BOOT_CHANGED);
    return true;
  }
  if (s_have_heartbeat && (boot_id != s_rdk_boot_id))
  {
    g_rdk_v1_linear_mm_s = 0;
    g_rdk_v1_angular_ddeg_s = 0;
    g_rdk_v1_motion_kind = RDK_V1_MOTION_NONE;
    s_have_motion = false;
  }
  s_rdk_boot_id = boot_id;
  s_rdk_state = rdk_state;
  s_have_heartbeat = true;
  g_rdk_v1_last_heartbeat_ms = now;
  return true;
}

static bool ProcessVelocity(const uint8_t *payload, uint32_t now)
{
  int16_t linear = ReadI16(&payload[0]);
  int16_t angular = ReadI16(&payload[2]);
  bool legal = true;
  if ((linear < -RDK_V1_REVERSE_MAX_MM_S) ||
      (linear > RDK_V1_LINEAR_MAX_MM_S)) { legal = false; }
  if ((angular < -RDK_V1_ANGULAR_MAX_DDEG_S) ||
      (angular > RDK_V1_ANGULAR_MAX_DDEG_S)) { legal = false; }
  if ((payload[4] != 0U) || ((payload[5] & 0xFCU) != 0U) ||
      !ReservedBytesAreZero(payload, 6U, 7U))
  {
    legal = false;
  }
  /* 第一阶段禁止零线速度原地旋转，避免未验收的小半径动作。 */
  if ((linear == 0) && (angular != 0)) { legal = false; }
  if (!legal)
  {
    ++g_rdk_v1_invalid_frame_count;
    g_rdk_v1_linear_mm_s = 0;
    g_rdk_v1_angular_ddeg_s = 0;
    s_have_motion = false;
    if (s_motion_armed) { LockFault(RDK_V1_LINK_FAULT_ILLEGAL_MOTION); }
    return true;
  }
  if ((g_rdk_v1_motion_kind == RDK_V1_MOTION_DISTANCE) &&
      ((linear != 0) || (angular != 0)))
  {
    ++g_rdk_v1_invalid_frame_count;
    if (s_motion_armed) { LockFault(RDK_V1_LINK_FAULT_ILLEGAL_MOTION); }
    return true;
  }
  g_rdk_v1_linear_mm_s = linear;
  g_rdk_v1_angular_ddeg_s = angular;
  g_rdk_v1_motion_kind = (linear == 0 && angular == 0) ?
      RDK_V1_MOTION_NONE : RDK_V1_MOTION_VELOCITY;
  g_rdk_v1_last_motion_ms = now;
  s_have_motion = true;
  return true;
}

static bool ProcessDistanceMove(const uint8_t *payload, uint32_t now)
{
  uint16_t motion_id = ReadU16(&payload[0]);
  uint16_t distance_mm = ReadU16(&payload[2]);
  uint16_t maximum_speed_mm_s = ReadU16(&payload[4]);
  uint8_t flags = payload[6];
  bool legal = true;

  if (motion_id == 0U) { legal = false; }
  if ((distance_mm < RDK_V1_DISTANCE_MIN_MM) ||
      (distance_mm > RDK_V1_DISTANCE_MAX_MM))
  {
    legal = false;
  }
  if ((maximum_speed_mm_s < RDK_V1_DISTANCE_SPEED_MIN_MM_S) ||
      (maximum_speed_mm_s > RDK_V1_DISTANCE_SPEED_MAX_MM_S))
  {
    legal = false;
  }
  /* 首版仅允许直线前进，flags和reserved均必须为0。 */
  if ((flags != 0U) || (payload[7] != 0U)) { legal = false; }

  if (!legal)
  {
    ++g_rdk_v1_invalid_frame_count;
    if (s_motion_armed) { LockFault(RDK_V1_LINK_FAULT_ILLEGAL_MOTION); }
    return true;
  }

  if (g_rdk_v1_motion_kind == RDK_V1_MOTION_VELOCITY)
  {
    ++g_rdk_v1_invalid_frame_count;
    if (s_motion_armed) { LockFault(RDK_V1_LINK_FAULT_ILLEGAL_MOTION); }
    return true;
  }
  if ((g_rdk_v1_motion_kind == RDK_V1_MOTION_NONE) &&
      (g_rdk_v1_motion_id != 0U) &&
      (motion_id == g_rdk_v1_motion_id))
  {
    /* 零速度取消后保留最后动作号，防止排队中的旧重发帧重新启动。 */
    ++g_rdk_v1_invalid_frame_count;
    if (s_motion_armed) { LockFault(RDK_V1_LINK_FAULT_ILLEGAL_MOTION); }
    return true;
  }
  if ((g_rdk_v1_motion_kind == RDK_V1_MOTION_DISTANCE) &&
      ((motion_id != g_rdk_v1_motion_id) ||
       (distance_mm != g_rdk_v1_distance_mm) ||
       (maximum_speed_mm_s != g_rdk_v1_distance_speed_mm_s)))
  {
    /* 重发同一动作只刷新年龄；运行中修改动作编号或参数必须锁止。 */
    ++g_rdk_v1_invalid_frame_count;
    if (s_motion_armed) { LockFault(RDK_V1_LINK_FAULT_ILLEGAL_MOTION); }
    return true;
  }

  g_rdk_v1_motion_id = motion_id;
  g_rdk_v1_distance_mm = distance_mm;
  g_rdk_v1_distance_speed_mm_s = maximum_speed_mm_s;
  g_rdk_v1_linear_mm_s = 0;
  g_rdk_v1_angular_ddeg_s = 0;
  g_rdk_v1_motion_kind = RDK_V1_MOTION_DISTANCE;
  g_rdk_v1_last_motion_ms = now;
  s_have_motion = true;
  return true;
}

static bool ProcessFrame(const uint8_t *frame, uint32_t now)
{
  uint16_t expected_crc;
  uint16_t received_crc;
  const uint8_t *payload = &frame[6];
  uint8_t message_id = frame[4];
  uint8_t expected_length;
  if ((frame[0] != RDK_V1_SOF0) || (frame[1] != RDK_V1_SOF1) ||
      (frame[2] != RDK_V1_VERSION) || (frame[5] > RDK_V1_PAYLOAD_MAX))
  {
    return false;
  }
  expected_length = (message_id == RDK_V1_MSG_HEARTBEAT ||
                     message_id == RDK_V1_MSG_VELOCITY ||
                     message_id == RDK_V1_MSG_DISTANCE_MOVE ||
                     message_id == RDK_V1_MSG_ESTOP) ? 8U : 0xFFU;
  if (frame[5] != expected_length) { return false; }
  expected_crc = CalculateCrc(frame, 14U);
  received_crc = ReadU16(&frame[14]);
  if (expected_crc != received_crc) { return false; }
  if (message_id == RDK_V1_MSG_HEARTBEAT)
  {
    return ProcessHeartbeat(payload, now);
  }
  if (message_id == RDK_V1_MSG_VELOCITY)
  {
    return ProcessVelocity(payload, now);
  }
  if (message_id == RDK_V1_MSG_DISTANCE_MOVE)
  {
    return ProcessDistanceMove(payload, now);
  }
  if (!ReservedBytesAreZero(payload, 4U, 7U)) { return false; }
  LockFault(RDK_V1_LINK_FAULT_EMERGENCY_STOP);
  return true;
}

static void ResynchronizeCandidate(void)
{
  uint8_t index;
  for (index = 1U; index + 1U < s_candidate_length; ++index)
  {
    if ((s_candidate[index] == RDK_V1_SOF0) &&
        (s_candidate[index + 1U] == RDK_V1_SOF1))
    {
      uint8_t remaining = (uint8_t)(s_candidate_length - index);
      memmove(s_candidate, &s_candidate[index], remaining);
      s_candidate_length = remaining;
      return;
    }
  }
  if ((s_candidate_length > 0U) &&
      (s_candidate[s_candidate_length - 1U] == RDK_V1_SOF0))
  {
    s_candidate[0] = RDK_V1_SOF0;
    s_candidate_length = 1U;
  }
  else
  {
    s_candidate_length = 0U;
  }
}

static void ConsumeByte(uint8_t byte, uint32_t now)
{
  if (s_candidate_length == 0U)
  {
    if (byte == RDK_V1_SOF0) { s_candidate[s_candidate_length++] = byte; }
    return;
  }
  if ((s_candidate_length == 1U) && (byte != RDK_V1_SOF1))
  {
    if (byte != RDK_V1_SOF0) { s_candidate_length = 0U; }
    return;
  }
  s_candidate[s_candidate_length++] = byte;
  if (s_candidate_length < RDK_V1_FRAME_LENGTH) { return; }
  if (ProcessFrame(s_candidate, now))
  {
    ++g_rdk_v1_valid_frame_count;
    s_candidate_length = 0U;
  }
  else
  {
    ++g_rdk_v1_invalid_frame_count;
    ResynchronizeCandidate();
  }
}

void RdkV1ActiveLink_TestInjectByte(uint8_t byte)
{
  uint8_t next = (uint8_t)((s_rx_head + 1U) % RDK_V1_RX_RING_LENGTH);
  if (next == s_rx_tail)
  {
    LockFault(RDK_V1_LINK_FAULT_RX_OVERFLOW);
    return;
  }
  s_rx_ring[s_rx_head] = byte;
  s_rx_head = next;
}

bool RdkV1ActiveLink_Init(void)
{
  s_rx_head = 0U;
  s_rx_tail = 0U;
  s_candidate_length = 0U;
  s_rdk_boot_id = 0U;
  s_rdk_state = 0U;
  s_have_heartbeat = false;
  s_have_motion = false;
  s_motion_armed = false;
  g_rdk_v1_valid_frame_count = 0U;
  g_rdk_v1_invalid_frame_count = 0U;
  g_rdk_v1_last_heartbeat_ms = 0U;
  g_rdk_v1_last_motion_ms = 0U;
  g_rdk_v1_linear_mm_s = 0;
  g_rdk_v1_angular_ddeg_s = 0;
  g_rdk_v1_motion_kind = RDK_V1_MOTION_NONE;
  g_rdk_v1_motion_id = 0U;
  g_rdk_v1_distance_mm = 0U;
  g_rdk_v1_distance_speed_mm_s = 0U;
  g_rdk_v1_fault = RDK_V1_LINK_FAULT_NONE;
  return HAL_UART_Receive_IT(&huart4, &s_uart_rx_byte, 1U) == HAL_OK;
}

void RdkV1ActiveLink_Task(void)
{
  uint32_t now = HAL_GetTick();
  while (s_rx_tail != s_rx_head)
  {
    uint8_t byte = s_rx_ring[s_rx_tail];
    s_rx_tail = (uint8_t)((s_rx_tail + 1U) % RDK_V1_RX_RING_LENGTH);
    ConsumeByte(byte, now);
  }
  if (s_motion_armed && (g_rdk_v1_fault == RDK_V1_LINK_FAULT_NONE))
  {
    if (!s_have_heartbeat ||
        ((uint32_t)(now - g_rdk_v1_last_heartbeat_ms) >
         RDK_V1_HEARTBEAT_TIMEOUT_MS))
    {
      LockFault(RDK_V1_LINK_FAULT_HEARTBEAT_TIMEOUT);
    }
    else if (!s_have_motion ||
             ((uint32_t)(now - g_rdk_v1_last_motion_ms) >
              RDK_V1_MOTION_TIMEOUT_MS))
    {
      LockFault(RDK_V1_LINK_FAULT_MOTION_TIMEOUT);
    }
  }
}

void RdkV1ActiveLink_SetMotionArmed(bool armed)
{
  if (armed == s_motion_armed) { return; }
  s_motion_armed = armed;
  if (!armed)
  {
    g_rdk_v1_linear_mm_s = 0;
    g_rdk_v1_angular_ddeg_s = 0;
    g_rdk_v1_motion_kind = RDK_V1_MOTION_NONE;
    s_have_motion = false;
  }
}

bool RdkV1ActiveLink_IsReady(void)
{
  uint32_t now = HAL_GetTick();
  return (g_rdk_v1_fault == RDK_V1_LINK_FAULT_NONE) && s_have_heartbeat &&
         ((s_rdk_state == 1U) || (s_rdk_state == 2U)) &&
         ((uint32_t)(now - g_rdk_v1_last_heartbeat_ms) <=
          RDK_V1_HEARTBEAT_TIMEOUT_MS);
}

bool RdkV1ActiveLink_GetCommand(int16_t *linear_mm_s,
                                int16_t *angular_ddeg_s)
{
  uint32_t now = HAL_GetTick();
  if (!s_motion_armed || !RdkV1ActiveLink_IsReady() || !s_have_motion ||
      ((uint32_t)(now - g_rdk_v1_last_motion_ms) >
       RDK_V1_MOTION_TIMEOUT_MS))
  {
    *linear_mm_s = 0;
    *angular_ddeg_s = 0;
    return false;
  }
  *linear_mm_s = g_rdk_v1_linear_mm_s;
  *angular_ddeg_s = g_rdk_v1_angular_ddeg_s;
  return g_rdk_v1_motion_kind != RDK_V1_MOTION_DISTANCE;
}

bool RdkV1ActiveLink_GetDistanceCommand(uint16_t *motion_id,
                                        uint16_t *distance_mm,
                                        uint16_t *maximum_speed_mm_s)
{
  uint32_t now = HAL_GetTick();
  if (!s_motion_armed || !RdkV1ActiveLink_IsReady() || !s_have_motion ||
      (g_rdk_v1_motion_kind != RDK_V1_MOTION_DISTANCE) ||
      ((uint32_t)(now - g_rdk_v1_last_motion_ms) >
       RDK_V1_MOTION_TIMEOUT_MS))
  {
    *motion_id = 0U;
    *distance_mm = 0U;
    *maximum_speed_mm_s = 0U;
    return false;
  }
  *motion_id = g_rdk_v1_motion_id;
  *distance_mm = g_rdk_v1_distance_mm;
  *maximum_speed_mm_s = g_rdk_v1_distance_speed_mm_s;
  return true;
}

void RdkV1ActiveLink_OnRxComplete(UART_HandleTypeDef *uart)
{
  if (uart->Instance != UART4) { return; }
  RdkV1ActiveLink_TestInjectByte(s_uart_rx_byte);
  if (HAL_UART_Receive_IT(&huart4, &s_uart_rx_byte, 1U) != HAL_OK)
  {
    LockFault(RDK_V1_LINK_FAULT_UART);
  }
}

void RdkV1ActiveLink_OnUartError(UART_HandleTypeDef *uart)
{
  if (uart->Instance != UART4) { return; }
  if (s_motion_armed) { LockFault(RDK_V1_LINK_FAULT_UART); }
  s_candidate_length = 0U;
  s_rx_tail = s_rx_head;
  (void)HAL_UART_Receive_IT(&huart4, &s_uart_rx_byte, 1U);
}
