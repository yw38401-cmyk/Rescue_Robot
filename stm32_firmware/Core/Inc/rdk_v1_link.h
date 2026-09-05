#ifndef RDK_V1_LINK_H
#define RDK_V1_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "robot_start_gate.h"
#include "stm32f4xx_hal.h"

#define RDK_V1_HEARTBEAT_TIMEOUT_MS 400U
#define RDK_V1_MOTION_TIMEOUT_MS    200U
#define RDK_V1_REMOTE_MOTION_TIMEOUT_MS 500U

typedef enum
{
  RDK_V1_MOTION_NONE = 0,
  RDK_V1_MOTION_VELOCITY = 1,
  RDK_V1_MOTION_DISTANCE = 2,
  RDK_V1_MOTION_PIVOT = 3
} RdkV1MotionKind;

typedef enum
{
  RDK_V1_FAULT_NONE = 0,
  RDK_V1_FAULT_HEARTBEAT_TIMEOUT = 1,
  RDK_V1_FAULT_MOTION_TIMEOUT = 2,
  RDK_V1_FAULT_BOOT_CHANGED = 3,
  RDK_V1_FAULT_EMERGENCY_STOP = 4,
  RDK_V1_FAULT_UART = 5,
  RDK_V1_FAULT_RX_OVERFLOW = 6,
  RDK_V1_FAULT_ILLEGAL_MOTION = 7
} RdkV1Fault;

typedef struct
{
  RdkV1MotionKind kind;
  int16_t linear_mm_s;
  int16_t angular_ddeg_s;
  uint16_t motion_id;
  uint16_t distance_mm;
  uint16_t maximum_speed_mm_s;
  int8_t pivot_direction;
  uint16_t pivot_wheel_speed_mm_s;
} RdkV1MotionCommand;

typedef struct
{
  uint8_t actuator_id;
  uint8_t control_mode;
  int16_t target_ddeg;
  uint16_t maximum_rate_ddeg_s;
} RdkV1ActuatorCommand;

/** 0x84 ODOMETRY 的固定8字节载荷。 */
typedef struct
{
  int16_t left_speed_mm_s;
  int16_t right_speed_mm_s;
  int16_t yaw_rate_ddeg_s;
  uint16_t sample_sequence;
} RdkV1Odometry;

typedef struct
{
  uint8_t stm_state;
  RobotAlliance alliance;
  uint16_t status_flags;
  uint16_t fault_code;
  uint16_t battery_mv;
  uint16_t battery_adc_raw;
  uint8_t battery_state;
  bool battery_calibrated;
  int16_t left_target_x100;
  int16_t right_target_x100;
  uint16_t left_pwm;
  uint16_t right_pwm;
  uint8_t selection_epoch;
  uint8_t start_epoch;
  bool announce_team;
  bool announce_start;
} RdkV1LocalStatus;

bool RdkV1Link_Init(void);
void RdkV1Link_Task(void);
void RdkV1Link_SetMotionArmed(bool armed);
void RdkV1Link_SetLocalStatus(const RdkV1LocalStatus *status);
void RdkV1Link_SetOdometry(const RdkV1Odometry *odometry);
bool RdkV1Link_IsHeartbeatReady(void);
/** true表示RDK当前周期心跳声明自己处于remote模式。 */
bool RdkV1Link_IsRemoteControlReady(void);
bool RdkV1Link_IsTeamConfirmed(RobotAlliance alliance,
                               uint8_t selection_epoch);
bool RdkV1Link_IsStartAcknowledged(RobotAlliance alliance,
                                   uint8_t start_epoch);
bool RdkV1Link_GetMotionCommand(RdkV1MotionCommand *command);
bool RdkV1Link_GetActuatorCommand(RdkV1ActuatorCommand *command);
RdkV1Fault RdkV1Link_GetFault(void);
uint16_t RdkV1Link_GetRdkBootId(void);

void RdkV1Link_OnRxComplete(UART_HandleTypeDef *uart);
void RdkV1Link_OnTxComplete(UART_HandleTypeDef *uart);
void RdkV1Link_OnUartError(UART_HandleTypeDef *uart);

/* USB CDC transport adapter.  The CDC callback only copies bytes into the
 * same parser ring; protocol parsing remains in the main-loop task. */
void RdkV1Link_OnUsbRxBytes(const uint8_t *bytes, uint32_t length);
void RdkV1Link_OnUsbTxComplete(void);

/* 主机测试入口：只把字节放入ISR同款环形队列，解析仍由Task完成。 */
void RdkV1Link_TestInjectByte(uint8_t byte);

extern volatile uint32_t g_rdk_v1_valid_frame_count;
extern volatile uint32_t g_rdk_v1_invalid_frame_count;
extern volatile uint32_t g_rdk_v1_rx_overflow_count;
extern volatile uint32_t g_rdk_v1_uart_error_count;

#endif
