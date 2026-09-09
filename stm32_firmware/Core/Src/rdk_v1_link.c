#include "rdk_v1_link.h"

#include <string.h>

#include "usart.h"
#include "usbd_cdc_if.h"

/* Formal control link: use the board's USBC500 USB CDC port.  UART4 remains
 * initialized as a wiring-compatible fallback, but it must not feed the V1
 * receive ring while USB CDC is selected. */
#define RDK_V1_USE_USB_CDC 1U

#define FRAME_SIZE                 16U
#define PAYLOAD_SIZE                8U
/* 运动期间每20 ms一帧、心跳每50 ms一帧；扩大环形缓冲，避免主循环
 * 被一次I2C访问或其他任务短暂占用时丢失连续心跳。 */
#define RX_RING_SIZE              512U
#define ACTUATOR_QUEUE_SIZE         4U
#define TX_ODOMETRY_PERIOD_MS      50U
#define TX_STATUS_PERIOD_MS       100U
#define TX_HANDSHAKE_PERIOD_MS    100U

#define SOF0                       0xA5U
#define SOF1                       0x5AU
#define VERSION                    0x01U

#define MSG_HEARTBEAT              0x01U
#define MSG_TEAM_CONFIRM           0x02U
#define MSG_START_ACK              0x03U
#define MSG_VELOCITY               0x10U
#define MSG_ACTUATOR               0x11U
#define MSG_DISTANCE               0x13U
#define MSG_PIVOT                  0x14U
#define MSG_ESTOP                  0x1FU
#define MSG_STATUS                 0x81U
#define MSG_TEAM_SELECTED          0x82U
#define MSG_START_REQUEST          0x83U
#define MSG_ODOMETRY               0x84U
#define MSG_FAULT_EVENT            0x85U
#define MSG_DIAGNOSTICS            0x86U
#define MSG_CONTROL_DEBUG          0x87U

#define RDK_STATE_READY             1U
#define RDK_STATE_RUNNING           2U
#define RDK_STATE_REMOTE_CONTROL    3U

volatile uint32_t g_rdk_v1_valid_frame_count;
volatile uint32_t g_rdk_v1_invalid_frame_count;
volatile uint32_t g_rdk_v1_rx_overflow_count;
volatile uint32_t g_rdk_v1_uart_error_count;
volatile uint32_t g_rdk_v1_heartbeat_timeout_count;
volatile uint32_t g_rdk_v1_motion_timeout_count;
volatile uint32_t g_rdk_v1_remote_exit_heartbeat_count;
volatile uint32_t g_rdk_v1_zero_velocity_rx_count;
volatile uint32_t g_rdk_v1_nonzero_velocity_rx_count;

static volatile uint8_t rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_write;
static volatile uint16_t rx_read;
#if !RDK_V1_USE_USB_CDC
static uint8_t rx_byte;
#endif
static uint8_t candidate[FRAME_SIZE];
static uint8_t candidate_length;

static uint8_t tx_frame[FRAME_SIZE];
static volatile bool tx_busy;
static volatile RdkV1Fault deferred_uart_fault;
static uint8_t tx_sequence;
static uint32_t last_odometry_tx_ms;
static uint32_t last_status_tx_ms;
static uint32_t last_handshake_tx_ms;
static uint32_t last_diagnostics_tx_ms;
static uint32_t last_control_debug_tx_ms;
static bool fault_event_pending;

static RdkV1LocalStatus local_status;
static RdkV1Odometry local_odometry;
static RdkV1MotionCommand pending_command;
static bool command_pending;
static RdkV1ActuatorCommand actuator_queue[ACTUATOR_QUEUE_SIZE];
static uint8_t actuator_queue_write;
static uint8_t actuator_queue_read;
static bool motion_armed;
static bool heartbeat_seen;
static bool heartbeat_ready;
static bool remote_control_ready;
static bool team_confirmed;
static bool start_acknowledged;
static uint16_t rdk_boot_id;
static uint16_t stm_boot_id;
static uint32_t last_heartbeat_ms;
static uint32_t last_motion_ms;
static uint16_t active_distance_motion_id;
static uint16_t active_distance_mm;
static uint16_t active_distance_speed;
static volatile RdkV1Fault link_fault;

static void RequestRemoteDeadmanStop(uint32_t now);

static uint16_t ReadU16(const uint8_t *data)
{
  return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static int16_t ReadI16(const uint8_t *data)
{
  return (int16_t)ReadU16(data);
}

static void WriteU16(uint8_t *data, uint16_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8);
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

static void LatchFault(RdkV1Fault fault)
{
  if (link_fault == RDK_V1_FAULT_NONE)
  {
    link_fault = fault;
    fault_event_pending = true;
  }
  motion_armed = false;
  command_pending = false;
}

static uint16_t ProtocolFaultCode(void)
{
  switch (link_fault)
  {
    case RDK_V1_FAULT_HEARTBEAT_TIMEOUT:
    case RDK_V1_FAULT_BOOT_CHANGED: return 0x0002U;
    case RDK_V1_FAULT_MOTION_TIMEOUT: return 0x0003U;
    case RDK_V1_FAULT_EMERGENCY_STOP: return 0x0004U;
    case RDK_V1_FAULT_UART:
    case RDK_V1_FAULT_RX_OVERFLOW: return 0x0005U;
    case RDK_V1_FAULT_ILLEGAL_MOTION: return 0x00F0U;
    default: return local_status.fault_code;
  }
}

static bool ReservedIsZero(const uint8_t *payload,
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

static void HandleHeartbeat(const uint8_t *payload, uint32_t now)
{
  uint16_t new_boot_id = ReadU16(&payload[4]);
  uint8_t rdk_state = payload[6];
  bool previous_remote_control_ready = remote_control_ready;
  if ((new_boot_id == 0U) || (rdk_state > 4U) || (payload[7] != 0U))
  {
    ++g_rdk_v1_invalid_frame_count;
    return;
  }
  if (heartbeat_seen && (new_boot_id != rdk_boot_id))
  {
    team_confirmed = false;
    start_acknowledged = false;
    if (motion_armed)
    {
      if (previous_remote_control_ready)
      {
        RequestRemoteDeadmanStop(now);
        motion_armed = false;
      }
      else
      {
        LatchFault(RDK_V1_FAULT_BOOT_CHANGED);
        return;
      }
    }
  }
  rdk_boot_id = new_boot_id;
  heartbeat_seen = true;
  heartbeat_ready = (rdk_state == RDK_STATE_READY) ||
      (rdk_state == RDK_STATE_RUNNING) ||
      (rdk_state == RDK_STATE_REMOTE_CONTROL);
  remote_control_ready = (rdk_state == RDK_STATE_REMOTE_CONTROL);
  if (previous_remote_control_ready && !remote_control_ready)
  {
    ++g_rdk_v1_remote_exit_heartbeat_count;
  }
  last_heartbeat_ms = now;
}

static void HandleTeamConfirm(const uint8_t *payload)
{
  bool valid = heartbeat_ready &&
      (ReadU16(payload) == rdk_boot_id) &&
      (payload[2] == (uint8_t)local_status.alliance) &&
      (payload[3] == local_status.selection_epoch) &&
      ((payload[4] == 0U) || (payload[4] == 1U)) &&
      ReservedIsZero(payload, 5U, 7U);
  if (!valid)
  {
    ++g_rdk_v1_invalid_frame_count;
    return;
  }
  team_confirmed = (payload[4] == 1U);
}

static void HandleStartAck(const uint8_t *payload)
{
  bool valid = heartbeat_ready && team_confirmed &&
      (ReadU16(payload) == rdk_boot_id) &&
      (payload[2] == local_status.start_epoch) &&
      (payload[3] == (uint8_t)local_status.alliance) &&
      ((payload[4] == 0U) || (payload[4] == 1U)) &&
      ReservedIsZero(payload, 5U, 7U);
  if (!valid)
  {
    ++g_rdk_v1_invalid_frame_count;
    return;
  }
  start_acknowledged = (payload[4] == 1U);
}

static void AcceptMotion(const RdkV1MotionCommand *command, uint32_t now)
{
  pending_command = *command;
  command_pending = true;
  last_motion_ms = now;
}

static void RequestRemoteDeadmanStop(uint32_t now)
{
  RdkV1MotionCommand command;

  /*
   * 电脑遥控是保持式死手控制：短暂收不到运动命令时立即回零，
   * 但不永久锁死整车。UART硬故障、人工急停和真实底盘故障仍锁止。
   */
  memset(&command, 0, sizeof(command));
  command.kind = RDK_V1_MOTION_VELOCITY;
  active_distance_motion_id = 0U;
  AcceptMotion(&command, now);
}

static void HandleVelocity(const uint8_t *payload, uint32_t now)
{
  RdkV1MotionCommand command;
  int16_t linear = ReadI16(payload);
  int16_t angular = ReadI16(&payload[2]);
  bool zero_command = (linear == 0) && (angular == 0);
  bool valid = (payload[4] == 0U) && (payload[5] == 0U) &&
      ReservedIsZero(payload, 6U, 7U) &&
      (linear >= -800) && (linear <= 3000) &&
      (angular >= -600) && (angular <= 600) &&
      !((linear == 0) && (angular != 0));
  if (!valid || (!motion_armed && !zero_command))
  {
    ++g_rdk_v1_invalid_frame_count;
    if (motion_armed) { LatchFault(RDK_V1_FAULT_ILLEGAL_MOTION); }
    return;
  }
  if ((active_distance_motion_id != 0U) && !zero_command)
  {
    LatchFault(RDK_V1_FAULT_ILLEGAL_MOTION);
    return;
  }
  if (zero_command)
  {
    active_distance_motion_id = 0U;
  }
  memset(&command, 0, sizeof(command));
  command.kind = RDK_V1_MOTION_VELOCITY;
  command.linear_mm_s = linear;
  command.angular_ddeg_s = angular;
  if (zero_command)
  {
    ++g_rdk_v1_zero_velocity_rx_count;
  }
  else
  {
    ++g_rdk_v1_nonzero_velocity_rx_count;
  }
  AcceptMotion(&command, now);
}

static void HandleDistance(const uint8_t *payload, uint32_t now)
{
  RdkV1MotionCommand command;
  uint16_t motion_id = ReadU16(payload);
  uint16_t distance_mm = ReadU16(&payload[2]);
  uint16_t speed_mm_s = ReadU16(&payload[4]);
  bool valid = motion_armed && (motion_id != 0U) &&
      (distance_mm >= 1U) && (distance_mm <= 4000U) &&
      (speed_mm_s >= 80U) && (speed_mm_s <= 900U) &&
      (payload[6] == 0U) && (payload[7] == 0U);
  if (!valid)
  {
    ++g_rdk_v1_invalid_frame_count;
    if (motion_armed) { LatchFault(RDK_V1_FAULT_ILLEGAL_MOTION); }
    return;
  }
  if (active_distance_motion_id != 0U)
  {
    if ((motion_id == active_distance_motion_id) &&
        (distance_mm == active_distance_mm) &&
        (speed_mm_s == active_distance_speed))
    {
      last_motion_ms = now;
      return;
    }
    LatchFault(RDK_V1_FAULT_ILLEGAL_MOTION);
    return;
  }
  active_distance_motion_id = motion_id;
  active_distance_mm = distance_mm;
  active_distance_speed = speed_mm_s;
  memset(&command, 0, sizeof(command));
  command.kind = RDK_V1_MOTION_DISTANCE;
  command.motion_id = motion_id;
  command.distance_mm = distance_mm;
  command.maximum_speed_mm_s = speed_mm_s;
  AcceptMotion(&command, now);
}

static void HandlePivot(const uint8_t *payload, uint32_t now)
{
  RdkV1MotionCommand command;
  int8_t direction = (int8_t)payload[0];
  uint16_t wheel_speed_mm_s = ReadU16(&payload[2]);
  bool valid = motion_armed &&
      ((direction == -1) || (direction == 1)) &&
      (payload[1] == 0U) &&
      (wheel_speed_mm_s >= 800U) && (wheel_speed_mm_s <= 900U) &&
      ReservedIsZero(payload, 4U, 7U);
  if (!valid)
  {
    ++g_rdk_v1_invalid_frame_count;
    if (motion_armed) { LatchFault(RDK_V1_FAULT_ILLEGAL_MOTION); }
    return;
  }
  if (active_distance_motion_id != 0U)
  {
    LatchFault(RDK_V1_FAULT_ILLEGAL_MOTION);
    return;
  }
  memset(&command, 0, sizeof(command));
  command.kind = RDK_V1_MOTION_PIVOT;
  command.pivot_direction = direction;
  command.pivot_wheel_speed_mm_s = wheel_speed_mm_s;
  AcceptMotion(&command, now);
}

static void HandleActuator(const uint8_t *payload)
{
  RdkV1ActuatorCommand command;
  uint8_t actuator_id = payload[0];
  uint8_t control_mode = payload[1];
  int16_t target_ddeg = ReadI16(&payload[2]);
  uint16_t rate_ddeg_s = ReadU16(&payload[4]);
  bool identifier_valid = (actuator_id == 1U) || (actuator_id == 2U);
  bool disable_valid = (control_mode == 0U) &&
      (target_ddeg == 0) && (rate_ddeg_s == 0U);
  bool angle_valid = motion_armed && (control_mode == 1U) &&
      (target_ddeg >= 1050) && (target_ddeg <= 1620) &&
      (rate_ddeg_s >= 10U) && (rate_ddeg_s <= 600U);
  bool valid = identifier_valid && (payload[6] == 0U) &&
      (payload[7] == 0U) && (disable_valid || angle_valid);

  if (!valid)
  {
    ++g_rdk_v1_invalid_frame_count;
    return;
  }
  command.actuator_id = actuator_id;
  command.control_mode = control_mode;
  command.target_ddeg = target_ddeg;
  command.maximum_rate_ddeg_s = rate_ddeg_s;
  {
    uint8_t next_write = (uint8_t)((actuator_queue_write + 1U) %
                                    ACTUATOR_QUEUE_SIZE);
    if (next_write == actuator_queue_read)
    {
      ++g_rdk_v1_invalid_frame_count;
      return;
    }
    actuator_queue[actuator_queue_write] = command;
    actuator_queue_write = next_write;
  }
}

static void HandleFrame(const uint8_t *frame)
{
  const uint8_t *payload = &frame[6];
  uint32_t now = HAL_GetTick();
  uint8_t message_id = frame[4];
  ++g_rdk_v1_valid_frame_count;
  switch (message_id)
  {
    case MSG_HEARTBEAT: HandleHeartbeat(payload, now); break;
    case MSG_TEAM_CONFIRM: HandleTeamConfirm(payload); break;
    case MSG_START_ACK: HandleStartAck(payload); break;
    case MSG_VELOCITY: HandleVelocity(payload, now); break;
    case MSG_ACTUATOR: HandleActuator(payload); break;
    case MSG_DISTANCE: HandleDistance(payload, now); break;
    case MSG_PIVOT: HandlePivot(payload, now); break;
    case MSG_ESTOP:
      if (ReservedIsZero(payload, 4U, 7U))
      {
        LatchFault(RDK_V1_FAULT_EMERGENCY_STOP);
      }
      else { ++g_rdk_v1_invalid_frame_count; }
      break;
    default:
      ++g_rdk_v1_invalid_frame_count;
      break;
  }
}

static bool FrameIsValid(const uint8_t *frame)
{
  uint16_t expected_crc;
  if ((frame[0] != SOF0) || (frame[1] != SOF1) ||
      (frame[2] != VERSION) || (frame[5] != PAYLOAD_SIZE))
  {
    return false;
  }
  expected_crc = Crc16(frame, 14U);
  return expected_crc == ReadU16(&frame[14]);
}

static void FeedParser(uint8_t byte)
{
  if (candidate_length == 0U)
  {
    if (byte == SOF0) { candidate[candidate_length++] = byte; }
    return;
  }
  if ((candidate_length == 1U) && (byte != SOF1))
  {
    candidate_length = (byte == SOF0) ? 1U : 0U;
    return;
  }
  candidate[candidate_length++] = byte;
  if (candidate_length == FRAME_SIZE)
  {
    if (FrameIsValid(candidate))
    {
      HandleFrame(candidate);
      candidate_length = 0U;
    }
    else
    {
      uint8_t index;
      uint8_t restart = 0U;
      ++g_rdk_v1_invalid_frame_count;
      for (index = 1U; index < FRAME_SIZE; ++index)
      {
        if ((candidate[index] == SOF0) &&
            ((index == FRAME_SIZE - 1U) ||
             (candidate[index + 1U] == SOF1)))
        {
          restart = index;
          break;
        }
      }
      if (restart != 0U)
      {
        candidate_length = (uint8_t)(FRAME_SIZE - restart);
        memmove(candidate, &candidate[restart], candidate_length);
      }
      else { candidate_length = 0U; }
    }
  }
}

static bool StartTransmit(uint8_t message_id, const uint8_t *payload)
{
  uint16_t crc;
  if (tx_busy) { return false; }
  memset(tx_frame, 0, sizeof(tx_frame));
  tx_frame[0] = SOF0;
  tx_frame[1] = SOF1;
  tx_frame[2] = VERSION;
  tx_frame[3] = tx_sequence++;
  tx_frame[4] = message_id;
  tx_frame[5] = PAYLOAD_SIZE;
  memcpy(&tx_frame[6], payload, PAYLOAD_SIZE);
  crc = Crc16(tx_frame, 14U);
  WriteU16(&tx_frame[14], crc);
  tx_busy = true;
#if RDK_V1_USE_USB_CDC
  if (CDC_Transmit_FS(tx_frame, FRAME_SIZE) != USBD_OK)
  {
    tx_busy = false;
    return false;
  }
#else
  if (HAL_UART_Transmit_IT(&huart4, tx_frame, FRAME_SIZE) != HAL_OK)
  {
    tx_busy = false;
    return false;
  }
#endif
  return true;
}

static void TransmitDueFrame(uint32_t now)
{
  uint8_t payload[PAYLOAD_SIZE] = {0U};
  if (tx_busy) { return; }
  if (fault_event_pending)
  {
    WriteU16(payload, ProtocolFaultCode());
    payload[4] = local_status.stm_state;
    payload[5] = 3U;
    if (StartTransmit(MSG_FAULT_EVENT, payload)) { fault_event_pending = false; }
    return;
  }
  if ((uint32_t)(now - last_handshake_tx_ms) >= TX_HANDSHAKE_PERIOD_MS)
  {
    if (local_status.announce_start)
    {
      payload[0] = (uint8_t)local_status.alliance;
      payload[1] = local_status.selection_epoch;
      payload[2] = local_status.start_epoch;
      WriteU16(&payload[4], stm_boot_id);
      if (StartTransmit(MSG_START_REQUEST, payload)) { last_handshake_tx_ms = now; }
      return;
    }
    if (local_status.announce_team)
    {
      payload[0] = (uint8_t)local_status.alliance;
      payload[1] = local_status.selection_epoch;
      WriteU16(&payload[2], stm_boot_id);
      if (StartTransmit(MSG_TEAM_SELECTED, payload)) { last_handshake_tx_ms = now; }
      return;
    }
  }
  if ((uint32_t)(now - last_control_debug_tx_ms) >= 100U)
  {
    WriteU16(payload, (uint16_t)local_status.left_target_x100);
    WriteU16(&payload[2], (uint16_t)local_status.right_target_x100);
    WriteU16(&payload[4], local_status.left_pwm);
    WriteU16(&payload[6], local_status.right_pwm);
    if (StartTransmit(MSG_CONTROL_DEBUG, payload))
    {
      last_control_debug_tx_ms = now;
    }
    return;
  }
  if ((uint32_t)(now - last_status_tx_ms) >= TX_STATUS_PERIOD_MS)
  {
    payload[0] = local_status.stm_state;
    payload[1] = (uint8_t)local_status.alliance;
    WriteU16(&payload[2], local_status.status_flags);
    WriteU16(&payload[4], local_status.fault_code);
    WriteU16(&payload[6], local_status.battery_mv);
    if (StartTransmit(MSG_STATUS, payload)) { last_status_tx_ms = now; }
    return;
  }
  if ((uint32_t)(now - last_odometry_tx_ms) >= TX_ODOMETRY_PERIOD_MS)
  {
    WriteU16(payload, (uint16_t)local_odometry.left_speed_mm_s);
    WriteU16(&payload[2], (uint16_t)local_odometry.right_speed_mm_s);
    WriteU16(&payload[4], (uint16_t)local_odometry.yaw_rate_ddeg_s);
    WriteU16(&payload[6], local_odometry.sample_sequence);
    if (StartTransmit(MSG_ODOMETRY, payload))
    {
      last_odometry_tx_ms = now;
    }
    return;
  }
  if ((uint32_t)(now - last_diagnostics_tx_ms) >= 500U)
  {
    uint32_t heartbeat_age_ms = heartbeat_seen ?
        (uint32_t)(now - last_heartbeat_ms) : 0xFFFFU;
    uint16_t heartbeat_age_10ms = (heartbeat_age_ms >= 655350U) ?
        0xFFFFU : (uint16_t)(heartbeat_age_ms / 10U);
    WriteU16(payload, local_status.battery_adc_raw);
    payload[2] = local_status.battery_state;
    payload[3] = local_status.battery_calibrated ? 1U : 0U;
    /* 诊断窗口直接报告心跳年龄，单位10 ms，便于定位远程死手。 */
    WriteU16(&payload[4], heartbeat_age_10ms);
    payload[6] = remote_control_ready ? 1U : 0U;
    payload[7] = heartbeat_seen ? 1U : 0U;
    if (StartTransmit(MSG_DIAGNOSTICS, payload))
    {
      last_diagnostics_tx_ms = now;
    }
  }
}

bool RdkV1Link_Init(void)
{
  uint32_t uid_mix;
  memset((void *)rx_ring, 0, sizeof(rx_ring));
  memset(&local_status, 0, sizeof(local_status));
  memset(&local_odometry, 0, sizeof(local_odometry));
  memset(&pending_command, 0, sizeof(pending_command));
  memset(actuator_queue, 0, sizeof(actuator_queue));
  rx_write = 0U;
  rx_read = 0U;
  candidate_length = 0U;
  tx_busy = false;
  tx_sequence = 0U;
  command_pending = false;
  actuator_queue_write = 0U;
  actuator_queue_read = 0U;
  motion_armed = false;
  heartbeat_seen = false;
  heartbeat_ready = false;
  remote_control_ready = false;
  team_confirmed = false;
  start_acknowledged = false;
  rdk_boot_id = 0U;
  active_distance_motion_id = 0U;
  link_fault = RDK_V1_FAULT_NONE;
  fault_event_pending = false;
  deferred_uart_fault = RDK_V1_FAULT_NONE;
  g_rdk_v1_valid_frame_count = 0U;
  g_rdk_v1_invalid_frame_count = 0U;
  g_rdk_v1_rx_overflow_count = 0U;
  g_rdk_v1_uart_error_count = 0U;
  g_rdk_v1_heartbeat_timeout_count = 0U;
  g_rdk_v1_motion_timeout_count = 0U;
  g_rdk_v1_remote_exit_heartbeat_count = 0U;
  g_rdk_v1_zero_velocity_rx_count = 0U;
  g_rdk_v1_nonzero_velocity_rx_count = 0U;
  last_status_tx_ms = HAL_GetTick();
  last_odometry_tx_ms = HAL_GetTick();
  last_handshake_tx_ms = HAL_GetTick();
  last_diagnostics_tx_ms = HAL_GetTick();
  uid_mix = HAL_GetUIDw0() ^ HAL_GetUIDw1() ^ HAL_GetUIDw2() ^ HAL_GetTick();
  stm_boot_id = (uint16_t)(uid_mix ^ (uid_mix >> 16));
  if (stm_boot_id == 0U) { stm_boot_id = 1U; }
#if RDK_V1_USE_USB_CDC
  /*
   * 正式USB CDC链路只能有一个接收生产者。UART4仍由CubeMX初始化，便于
   * 必要时回退，但不得同时把UART字节写入USB正在使用的协议环形缓冲。
   */
  return true;
#else
  return HAL_UART_Receive_IT(&huart4, &rx_byte, 1U) == HAL_OK;
#endif
}

void RdkV1Link_Task(void)
{
  uint32_t now = HAL_GetTick();
  while (rx_read != rx_write)
  {
    uint8_t byte = rx_ring[rx_read];
    rx_read = (uint16_t)((rx_read + 1U) % RX_RING_SIZE);
    FeedParser(byte);
  }
  /*
   * FeedParser()处理心跳/运动帧时会读取HAL_GetTick()并更新最后接收时刻。
   * 必须在解析后刷新now；否则解析恰好跨越1 ms时，旧now减去更新后的
   * 时间戳会发生uint32_t下溢，被误判为持续约49天的通信超时。
   */
  now = HAL_GetTick();
  if (deferred_uart_fault != RDK_V1_FAULT_NONE)
  {
    RdkV1Fault fault = deferred_uart_fault;
    deferred_uart_fault = RDK_V1_FAULT_NONE;
    LatchFault(fault);
  }
  if (heartbeat_seen &&
      ((uint32_t)(now - last_heartbeat_ms) > RDK_V1_HEARTBEAT_TIMEOUT_MS))
  {
    ++g_rdk_v1_heartbeat_timeout_count;
    bool timed_out_remote_control = remote_control_ready;
    heartbeat_ready = false;
    remote_control_ready = false;
    team_confirmed = false;
    start_acknowledged = false;
    if (motion_armed)
    {
      if (timed_out_remote_control)
      {
        RequestRemoteDeadmanStop(now);
        motion_armed = false;
      }
      else
      {
        LatchFault(RDK_V1_FAULT_HEARTBEAT_TIMEOUT);
      }
    }
  }
  if (motion_armed)
  {
    uint32_t motion_timeout_ms = remote_control_ready ?
        RDK_V1_REMOTE_MOTION_TIMEOUT_MS : RDK_V1_MOTION_TIMEOUT_MS;
    if ((uint32_t)(now - last_motion_ms) > motion_timeout_ms)
    {
      ++g_rdk_v1_motion_timeout_count;
      if (remote_control_ready)
      {
        RequestRemoteDeadmanStop(now);
      }
      else
      {
        LatchFault(RDK_V1_FAULT_MOTION_TIMEOUT);
      }
    }
  }
  TransmitDueFrame(now);
}

void RdkV1Link_SetMotionArmed(bool armed)
{
  if (link_fault != RDK_V1_FAULT_NONE) { armed = false; }
  if (armed && !motion_armed)
  {
    last_motion_ms = HAL_GetTick();
  }
  motion_armed = armed;
}

void RdkV1Link_SetLocalStatus(const RdkV1LocalStatus *status)
{
  if (status == NULL) { return; }
  if ((status->alliance != local_status.alliance) ||
      (status->selection_epoch != local_status.selection_epoch))
  {
    team_confirmed = false;
    start_acknowledged = false;
  }
  if (status->start_epoch != local_status.start_epoch)
  {
    start_acknowledged = false;
  }
  local_status = *status;
}

void RdkV1Link_SetOdometry(const RdkV1Odometry *odometry)
{
  if (odometry == NULL) { return; }
  local_odometry = *odometry;
}

bool RdkV1Link_IsHeartbeatReady(void) { return heartbeat_ready; }

bool RdkV1Link_IsRemoteControlReady(void)
{
  return heartbeat_ready && remote_control_ready;
}

bool RdkV1Link_IsTeamConfirmed(RobotAlliance alliance, uint8_t selection_epoch)
{
  return team_confirmed && heartbeat_ready &&
      (alliance == local_status.alliance) &&
      (selection_epoch == local_status.selection_epoch);
}

bool RdkV1Link_IsStartAcknowledged(RobotAlliance alliance, uint8_t start_epoch)
{
  return start_acknowledged && heartbeat_ready && team_confirmed &&
      (alliance == local_status.alliance) &&
      (start_epoch == local_status.start_epoch);
}

bool RdkV1Link_GetMotionCommand(RdkV1MotionCommand *command)
{
  if ((command == NULL) || !command_pending) { return false; }
  *command = pending_command;
  command_pending = false;
  return true;
}

bool RdkV1Link_GetActuatorCommand(RdkV1ActuatorCommand *command)
{
  if ((command == NULL) || (actuator_queue_read == actuator_queue_write))
  {
    return false;
  }
  *command = actuator_queue[actuator_queue_read];
  actuator_queue_read = (uint8_t)((actuator_queue_read + 1U) %
                                  ACTUATOR_QUEUE_SIZE);
  return true;
}

RdkV1Fault RdkV1Link_GetFault(void) { return link_fault; }
uint16_t RdkV1Link_GetRdkBootId(void) { return rdk_boot_id; }

void RdkV1Link_OnRxComplete(UART_HandleTypeDef *uart)
{
#if RDK_V1_USE_USB_CDC
  (void)uart;
#else
  uint16_t next;
  if ((uart == NULL) || (uart->Instance != UART4)) { return; }
  next = (uint16_t)((rx_write + 1U) % RX_RING_SIZE);
  if (next == rx_read)
  {
    ++g_rdk_v1_rx_overflow_count;
    if (motion_armed) { deferred_uart_fault = RDK_V1_FAULT_RX_OVERFLOW; }
  }
  else
  {
    rx_ring[rx_write] = rx_byte;
    rx_write = next;
  }
  if (HAL_UART_Receive_IT(&huart4, &rx_byte, 1U) != HAL_OK)
  {
    if (motion_armed) { deferred_uart_fault = RDK_V1_FAULT_UART; }
  }
#endif
}

void RdkV1Link_OnTxComplete(UART_HandleTypeDef *uart)
{
#if RDK_V1_USE_USB_CDC
  (void)uart;
#else
  if ((uart != NULL) && (uart->Instance == UART4)) { tx_busy = false; }
#endif
}

void RdkV1Link_OnUartError(UART_HandleTypeDef *uart)
{
#if RDK_V1_USE_USB_CDC
  (void)uart;
#else
  if ((uart == NULL) || (uart->Instance != UART4)) { return; }
  ++g_rdk_v1_uart_error_count;
  candidate_length = 0U;
  if (motion_armed) { deferred_uart_fault = RDK_V1_FAULT_UART; }
  (void)HAL_UART_Receive_IT(&huart4, &rx_byte, 1U);
#endif
}

void RdkV1Link_OnUsbRxBytes(const uint8_t *bytes, uint32_t length)
{
  uint32_t index;
  for (index = 0U; index < length; ++index)
  {
    uint16_t next_write = (uint16_t)((rx_write + 1U) % RX_RING_SIZE);
    if (next_write == rx_read)
    {
      ++g_rdk_v1_rx_overflow_count;
      LatchFault(RDK_V1_FAULT_RX_OVERFLOW);
      break;
    }
    rx_ring[rx_write] = bytes[index];
    rx_write = next_write;
  }
}

void RdkV1Link_OnUsbTxComplete(void)
{
  tx_busy = false;
}

void RdkV1Link_TestInjectByte(uint8_t byte)
{
  uint16_t next = (uint16_t)((rx_write + 1U) % RX_RING_SIZE);
  if (next == rx_read) { ++g_rdk_v1_rx_overflow_count; return; }
  rx_ring[rx_write] = byte;
  rx_write = next;
}
