#ifndef RDK_V1_ACTIVE_LINK_H
#define RDK_V1_ACTIVE_LINK_H

#include "stm32f4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

#define RDK_V1_HEARTBEAT_TIMEOUT_MS 400U
#define RDK_V1_MOTION_TIMEOUT_MS    200U
#define RDK_V1_LINEAR_MAX_MM_S      300
#define RDK_V1_REVERSE_MAX_MM_S     150
#define RDK_V1_ANGULAR_MAX_DDEG_S   400
#define RDK_V1_DISTANCE_MIN_MM         1U
#define RDK_V1_DISTANCE_MAX_MM      4000U
#define RDK_V1_DISTANCE_SPEED_MIN_MM_S 80U
#define RDK_V1_DISTANCE_SPEED_MAX_MM_S 300U

typedef enum
{
  RDK_V1_MOTION_NONE = 0,
  RDK_V1_MOTION_VELOCITY = 1,
  RDK_V1_MOTION_DISTANCE = 2
} RdkV1MotionKind;

typedef enum
{
  RDK_V1_LINK_FAULT_NONE = 0,
  RDK_V1_LINK_FAULT_HEARTBEAT_TIMEOUT = 1,
  RDK_V1_LINK_FAULT_MOTION_TIMEOUT = 2,
  RDK_V1_LINK_FAULT_BOOT_CHANGED = 3,
  RDK_V1_LINK_FAULT_EMERGENCY_STOP = 4,
  RDK_V1_LINK_FAULT_UART = 5,
  RDK_V1_LINK_FAULT_RX_OVERFLOW = 6,
  RDK_V1_LINK_FAULT_ILLEGAL_MOTION = 7
} RdkV1LinkFault;

extern volatile uint32_t g_rdk_v1_valid_frame_count;
extern volatile uint32_t g_rdk_v1_invalid_frame_count;
extern volatile uint32_t g_rdk_v1_last_heartbeat_ms;
extern volatile uint32_t g_rdk_v1_last_motion_ms;
extern volatile int16_t g_rdk_v1_linear_mm_s;
extern volatile int16_t g_rdk_v1_angular_ddeg_s;
extern volatile RdkV1MotionKind g_rdk_v1_motion_kind;
extern volatile uint16_t g_rdk_v1_motion_id;
extern volatile uint16_t g_rdk_v1_distance_mm;
extern volatile uint16_t g_rdk_v1_distance_speed_mm_s;
extern volatile RdkV1LinkFault g_rdk_v1_fault;

bool RdkV1ActiveLink_Init(void);
void RdkV1ActiveLink_Task(void);
void RdkV1ActiveLink_SetMotionArmed(bool armed);
bool RdkV1ActiveLink_IsReady(void);
bool RdkV1ActiveLink_GetCommand(int16_t *linear_mm_s,
                                int16_t *angular_ddeg_s);
bool RdkV1ActiveLink_GetDistanceCommand(uint16_t *motion_id,
                                        uint16_t *distance_mm,
                                        uint16_t *maximum_speed_mm_s);
void RdkV1ActiveLink_OnRxComplete(UART_HandleTypeDef *uart);
void RdkV1ActiveLink_OnUartError(UART_HandleTypeDef *uart);

/* 仅供主机单元测试注入字节，不在中断中解析协议。 */
void RdkV1ActiveLink_TestInjectByte(uint8_t byte);

#endif
