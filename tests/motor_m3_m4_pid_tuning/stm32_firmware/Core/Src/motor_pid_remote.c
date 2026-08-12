#include "motor_pid_remote.h"

#include "motor_pid_tuning.h"
#include "pb3_buzzer.h"
#include "usart.h"

#include <stdio.h>

#define REMOTE_RX_QUEUE_SIZE       128U
#define REMOTE_ARM_WINDOW_MS      2000U
#define TELEMETRY_RUNNING_MS       100U
#define TELEMETRY_IDLE_MS          500U

volatile uint32_t g_motor_pid_remote_valid_frames = 0U;
volatile uint32_t g_motor_pid_remote_invalid_frames = 0U;
volatile uint32_t g_motor_pid_remote_rx_overflow = 0U;
volatile uint32_t g_motor_pid_remote_uart_errors = 0U;
volatile uint32_t g_motor_pid_remote_tx_dropped = 0U;
volatile uint8_t g_motor_pid_remote_last_command = 0U;
volatile uint8_t g_motor_pid_remote_last_result = 0U;
volatile bool g_motor_pid_remote_armed = false;

static uint8_t s_uart_rx_byte;
static volatile uint8_t s_rx_queue[REMOTE_RX_QUEUE_SIZE];
static volatile uint16_t s_rx_write_index;
static volatile uint16_t s_rx_read_index;
static uint8_t s_candidate[MOTOR_PID_REMOTE_FRAME_SIZE];
static uint8_t s_candidate_length;
static bool s_tx_busy;
static char s_tx_text[512];
static uint32_t s_last_telemetry_ms;
static uint32_t s_armed_ms;
static uint8_t s_last_state;
static uint32_t s_last_press_count;
static uint8_t s_last_sequence;
static uint8_t s_last_message_id;
static bool s_have_last_frame;

static int16_t ReadInt16Le(const uint8_t *data)
{
  uint16_t value = (uint16_t)data[0];
  value |= (uint16_t)((uint16_t)data[1] << 8);
  return (int16_t)value;
}

static uint16_t ReadUint16Le(const uint8_t *data)
{
  uint16_t value = (uint16_t)data[0];
  value |= (uint16_t)((uint16_t)data[1] << 8);
  return value;
}

static uint32_t ReadUint32Le(const uint8_t *data)
{
  uint32_t value = (uint32_t)data[0];
  value |= (uint32_t)data[1] << 8;
  value |= (uint32_t)data[2] << 16;
  value |= (uint32_t)data[3] << 24;
  return value;
}

static bool BytesAreZero(const uint8_t *data, uint8_t length)
{
  uint8_t index;

  for (index = 0U; index < length; index++)
  {
    if (data[index] != 0U)
    {
      return false;
    }
  }
  return true;
}

uint16_t MotorPidRemote_Crc16(const uint8_t *data, uint16_t length)
{
  uint16_t crc = 0xFFFFU;
  uint16_t index;
  uint8_t bit;

  for (index = 0U; index < length; index++)
  {
    crc ^= (uint16_t)((uint16_t)data[index] << 8);
    for (bit = 0U; bit < 8U; bit++)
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

static int32_t FloatToX100(float value)
{
  if (value >= 0.0f)
  {
    return (int32_t)(value * 100.0f + 0.5f);
  }
  return (int32_t)(value * 100.0f - 0.5f);
}

static bool StartReceiveInterrupt(void)
{
  return HAL_UART_Receive_IT(&huart4, &s_uart_rx_byte, 1U) == HAL_OK;
}

void MotorPidRemote_OnRxComplete(UART_HandleTypeDef *huart)
{
  uint16_t next_index;

  if (huart != &huart4)
  {
    return;
  }

  next_index = (uint16_t)((s_rx_write_index + 1U) % REMOTE_RX_QUEUE_SIZE);
  if (next_index == s_rx_read_index)
  {
    g_motor_pid_remote_rx_overflow++;
  }
  else
  {
    s_rx_queue[s_rx_write_index] = s_uart_rx_byte;
    s_rx_write_index = next_index;
  }

  if (!StartReceiveInterrupt())
  {
    g_motor_pid_remote_uart_errors++;
  }
}

void MotorPidRemote_OnTxComplete(UART_HandleTypeDef *huart)
{
  if (huart == &huart4)
  {
    s_tx_busy = false;
  }
}

void MotorPidRemote_OnUartError(UART_HandleTypeDef *huart)
{
  if (huart != &huart4)
  {
    return;
  }

  g_motor_pid_remote_uart_errors++;
  if (!StartReceiveInterrupt())
  {
    g_motor_pid_remote_uart_errors++;
  }
}

static void RecordResult(uint8_t command, MotorPidRemoteResult result)
{
  g_motor_pid_remote_last_command = command;
  g_motor_pid_remote_last_result = (uint8_t)result;
}

static MotorPidRemoteResult ProcessSetGains(const uint8_t *payload)
{
  float kp;
  float ki;
  float kd;

  if (!BytesAreZero(&payload[6], 2U))
  {
    return MOTOR_PID_REMOTE_RESULT_BAD_FRAME;
  }
  kp = (float)ReadInt16Le(&payload[0]) / 100.0f;
  ki = (float)ReadInt16Le(&payload[2]) / 100.0f;
  kd = (float)ReadInt16Le(&payload[4]) / 100.0f;
  if (!MotorPidTuning_SetGains(kp, ki, kd))
  {
    if (g_motor_pid_state != MOTOR_PID_WAITING_START)
    {
      return MOTOR_PID_REMOTE_RESULT_BAD_STATE;
    }
    return MOTOR_PID_REMOTE_RESULT_OUT_OF_RANGE;
  }
  return MOTOR_PID_REMOTE_RESULT_OK;
}

static MotorPidRemoteResult ProcessSetTarget(const uint8_t *payload)
{
  float target;
  float m3_target;
  float m4_target;
  float feedforward;
  target = (float)ReadInt16Le(&payload[0]) / 100.0f;
  feedforward = (float)ReadUint16Le(&payload[2]);
  m3_target = (float)ReadInt16Le(&payload[4]) / 100.0f;
  m4_target = (float)ReadInt16Le(&payload[6]) / 100.0f;
  if ((m3_target == 0.0f) && (m4_target == 0.0f))
  {
    m3_target = target;
    m4_target = target;
  }
  if (!MotorPidTuning_SetWheelTargets(m3_target, m4_target, feedforward))
  {
    if (g_motor_pid_state != MOTOR_PID_WAITING_START)
    {
      return MOTOR_PID_REMOTE_RESULT_BAD_STATE;
    }
    return MOTOR_PID_REMOTE_RESULT_OUT_OF_RANGE;
  }
  return MOTOR_PID_REMOTE_RESULT_OK;
}

static MotorPidRemoteResult ProcessArm(const uint8_t *payload, uint32_t now)
{
  if ((ReadUint32Le(payload) != MOTOR_PID_REMOTE_MAGIC) ||
      !BytesAreZero(&payload[4], 4U))
  {
    return MOTOR_PID_REMOTE_RESULT_BAD_FRAME;
  }
  if (g_motor_pid_state != MOTOR_PID_WAITING_START)
  {
    return MOTOR_PID_REMOTE_RESULT_BAD_STATE;
  }

  g_motor_pid_remote_armed = true;
  s_armed_ms = now;
  return MOTOR_PID_REMOTE_RESULT_OK;
}

static MotorPidRemoteResult ProcessStart(const uint8_t *payload,
                                         uint32_t now)
{
  if ((ReadUint32Le(payload) != MOTOR_PID_REMOTE_MAGIC) ||
      !BytesAreZero(&payload[4], 4U))
  {
    return MOTOR_PID_REMOTE_RESULT_BAD_FRAME;
  }
  if (!g_motor_pid_remote_armed ||
      ((uint32_t)(now - s_armed_ms) > REMOTE_ARM_WINDOW_MS))
  {
    g_motor_pid_remote_armed = false;
    return MOTOR_PID_REMOTE_RESULT_NOT_ARMED;
  }

  g_motor_pid_remote_armed = false;
  if (!MotorPidTuning_RequestRemoteStart())
  {
    return MOTOR_PID_REMOTE_RESULT_BAD_STATE;
  }
  return MOTOR_PID_REMOTE_RESULT_OK;
}

static MotorPidRemoteResult ProcessStop(const uint8_t *payload)
{
  if (!BytesAreZero(&payload[2], 6U))
  {
    return MOTOR_PID_REMOTE_RESULT_BAD_FRAME;
  }

  MotorPidTuning_EmergencyStop();
  g_motor_pid_remote_armed = false;
  return MOTOR_PID_REMOTE_RESULT_OK;
}

static void ProcessFrame(const uint8_t *frame)
{
  uint16_t received_crc;
  uint16_t calculated_crc;
  uint8_t sequence;
  uint8_t command;
  MotorPidRemoteResult result;
  uint32_t now = HAL_GetTick();

  command = frame[4];
  if ((frame[0] != 0xA5U) || (frame[1] != 0x5AU) ||
      (frame[2] != MOTOR_PID_REMOTE_VERSION) || (frame[5] != 8U))
  {
    g_motor_pid_remote_invalid_frames++;
    RecordResult(command, MOTOR_PID_REMOTE_RESULT_BAD_FRAME);
    return;
  }

  received_crc = ReadUint16Le(&frame[14]);
  calculated_crc = MotorPidRemote_Crc16(frame, 14U);
  if (received_crc != calculated_crc)
  {
    g_motor_pid_remote_invalid_frames++;
    RecordResult(command, MOTOR_PID_REMOTE_RESULT_BAD_FRAME);
    return;
  }

  sequence = frame[3];
  if (s_have_last_frame && (sequence == s_last_sequence) &&
      (command == s_last_message_id))
  {
    RecordResult(command, MOTOR_PID_REMOTE_RESULT_DUPLICATE);
    return;
  }
  s_have_last_frame = true;
  s_last_sequence = sequence;
  s_last_message_id = command;

  result = MOTOR_PID_REMOTE_RESULT_UNSUPPORTED;
  if (command == MOTOR_PID_REMOTE_CMD_SET_GAINS)
  {
    result = ProcessSetGains(&frame[6]);
  }
  else if (command == MOTOR_PID_REMOTE_CMD_SET_TARGET)
  {
    result = ProcessSetTarget(&frame[6]);
  }
  else if (command == MOTOR_PID_REMOTE_CMD_ARM)
  {
    result = ProcessArm(&frame[6], now);
  }
  else if (command == MOTOR_PID_REMOTE_CMD_START)
  {
    result = ProcessStart(&frame[6], now);
  }
  else if (command == MOTOR_PID_REMOTE_CMD_STOP)
  {
    result = ProcessStop(&frame[6]);
  }

  g_motor_pid_remote_valid_frames++;
  RecordResult(command, result);
}

static void ConsumeByte(uint8_t value)
{
  if (s_candidate_length == 0U)
  {
    if (value == 0xA5U)
    {
      s_candidate[0] = value;
      s_candidate_length = 1U;
    }
    return;
  }

  if (s_candidate_length == 1U)
  {
    if (value == 0x5AU)
    {
      s_candidate[1] = value;
      s_candidate_length = 2U;
    }
    else if (value != 0xA5U)
    {
      s_candidate_length = 0U;
    }
    return;
  }

  s_candidate[s_candidate_length] = value;
  s_candidate_length++;
  if (s_candidate_length == MOTOR_PID_REMOTE_FRAME_SIZE)
  {
    ProcessFrame(s_candidate);
    s_candidate_length = 0U;
  }
}

static void ProcessReceiveQueue(void)
{
  uint8_t value;

  while (s_rx_read_index != s_rx_write_index)
  {
    value = s_rx_queue[s_rx_read_index];
    s_rx_read_index =
        (uint16_t)((s_rx_read_index + 1U) % REMOTE_RX_QUEUE_SIZE);
    ConsumeByte(value);
  }
}

static void SendTelemetry(void)
{
  int length;
  uint32_t key_start;
  uint32_t key_red;
  uint32_t key_blue;

  if (s_tx_busy)
  {
    g_motor_pid_remote_tx_dropped++;
    return;
  }

  key_start = 0U;
  key_red = 0U;
  key_blue = 0U;
  if (HAL_GPIO_ReadPin(KEY_START_GPIO_Port,
                       KEY_START_Pin) == GPIO_PIN_RESET)
  {
    key_start = 1U;
  }
  if (HAL_GPIO_ReadPin(KEY_RED_GPIO_Port,
                       KEY_RED_Pin) == GPIO_PIN_RESET)
  {
    key_red = 1U;
  }
  if (HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port,
                       KEY_BLUE_Pin) == GPIO_PIN_RESET)
  {
    key_blue = 1U;
  }

  length = snprintf(s_tx_text, sizeof(s_tx_text),
                    "PID state=%u elapsed_ms=%lu target_x100=%ld "
                    "m3_target_x100=%ld m4_target_x100=%ld "
                    "kp_x100=%ld ki_x100=%ld kd_x100=%ld "
                    "m3_speed_x100=%ld m4_speed_x100=%ld "
                    "m3_error_x100=%ld m4_error_x100=%ld "
                    "m3_pwm=%u m4_pwm=%u log_count=%u invalid_m3=%lu "
                    "key_start=%lu key_red=%lu key_blue=%lu "
                    "buzzer=%u press_count=%lu armed=%u "
                    "rx_ok=%lu rx_bad=%lu overflow=%lu uart_err=%lu "
                    "last_cmd=%u last_result=%u\r\n",
                    (unsigned int)g_motor_pid_state,
                    (unsigned long)g_motor_pid_elapsed_ms,
                    (long)FloatToX100(g_motor_pid_target),
                    (long)FloatToX100(g_motor_pid_m3_target),
                    (long)FloatToX100(g_motor_pid_m4_target),
                    (long)FloatToX100(g_motor_pid_kp),
                    (long)FloatToX100(g_motor_pid_ki),
                    (long)FloatToX100(g_motor_pid_kd),
                    (long)FloatToX100(g_motor_pid_m3_speed),
                    (long)FloatToX100(g_motor_pid_m4_speed),
                    (long)FloatToX100(g_motor_pid_m3_error),
                    (long)FloatToX100(g_motor_pid_m4_error),
                    (unsigned int)g_motor_pid_m3_pwm,
                    (unsigned int)g_motor_pid_m4_pwm,
                    (unsigned int)g_motor_pid_log_count,
                    (unsigned long)g_motor_pid_m3_invalid_transitions,
                    (unsigned long)key_start,
                    (unsigned long)key_red,
                    (unsigned long)key_blue,
                    (unsigned int)g_pb3_buzzer_active,
                    (unsigned long)g_pb3_buzzer_press_count,
                    (unsigned int)g_motor_pid_remote_armed,
                    (unsigned long)g_motor_pid_remote_valid_frames,
                    (unsigned long)g_motor_pid_remote_invalid_frames,
                    (unsigned long)g_motor_pid_remote_rx_overflow,
                    (unsigned long)g_motor_pid_remote_uart_errors,
                    (unsigned int)g_motor_pid_remote_last_command,
                    (unsigned int)g_motor_pid_remote_last_result);
  if ((length <= 0) || ((uint32_t)length >= sizeof(s_tx_text)))
  {
    g_motor_pid_remote_tx_dropped++;
    return;
  }

  s_tx_busy = true;
  if (HAL_UART_Transmit_IT(&huart4, (uint8_t *)s_tx_text,
                           (uint16_t)length) != HAL_OK)
  {
    s_tx_busy = false;
    g_motor_pid_remote_tx_dropped++;
  }
}

bool MotorPidRemote_Init(void)
{
  uint32_t now = HAL_GetTick();

  g_motor_pid_remote_valid_frames = 0U;
  g_motor_pid_remote_invalid_frames = 0U;
  g_motor_pid_remote_rx_overflow = 0U;
  g_motor_pid_remote_uart_errors = 0U;
  g_motor_pid_remote_tx_dropped = 0U;
  g_motor_pid_remote_last_command = 0U;
  g_motor_pid_remote_last_result = 0U;
  g_motor_pid_remote_armed = false;
  s_rx_write_index = 0U;
  s_rx_read_index = 0U;
  s_candidate_length = 0U;
  s_tx_busy = false;
  s_last_telemetry_ms = now - TELEMETRY_IDLE_MS;
  s_armed_ms = now;
  s_last_state = 0xFFU;
  s_last_press_count = 0U;
  s_have_last_frame = false;

  if (huart4.Instance != UART4)
  {
    return false;
  }
  return StartReceiveInterrupt();
}

void MotorPidRemote_Stop(void)
{
  g_motor_pid_remote_armed = false;
}

void MotorPidRemote_Task(void)
{
  uint32_t now;
  uint32_t telemetry_period;
  uint8_t state;
  bool state_changed;
  bool press_changed;

  ProcessReceiveQueue();

  /*
   * ARM处理会更新s_armed_ms，因此必须在收完命令后重新采样时间。
   * 否则刚好跨越1 ms时，旧now减去新的s_armed_ms会无符号下溢，
   * 导致合法ARM被立即误判为超时。
   */
  now = HAL_GetTick();
  state = (uint8_t)g_motor_pid_state;

  if (g_motor_pid_remote_armed &&
      ((uint32_t)(now - s_armed_ms) > REMOTE_ARM_WINDOW_MS))
  {
    g_motor_pid_remote_armed = false;
  }

  if (state == (uint8_t)MOTOR_PID_RUNNING)
  {
    telemetry_period = TELEMETRY_RUNNING_MS;
  }
  else
  {
    telemetry_period = TELEMETRY_IDLE_MS;
  }
  state_changed = state != s_last_state;
  press_changed = g_pb3_buzzer_press_count != s_last_press_count;
  if (state_changed || press_changed ||
      ((uint32_t)(now - s_last_telemetry_ms) >= telemetry_period))
  {
    SendTelemetry();
    s_last_telemetry_ms = now;
    s_last_state = state;
    s_last_press_count = g_pb3_buzzer_press_count;
  }
}
