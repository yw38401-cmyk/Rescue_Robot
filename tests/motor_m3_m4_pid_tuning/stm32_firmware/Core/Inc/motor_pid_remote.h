#ifndef MOTOR_PID_REMOTE_H
#define MOTOR_PID_REMOTE_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_PID_REMOTE_FRAME_SIZE       16U
#define MOTOR_PID_REMOTE_VERSION          0xD1U
#define MOTOR_PID_REMOTE_CMD_SET_GAINS    0x72U
#define MOTOR_PID_REMOTE_CMD_SET_TARGET   0x73U
#define MOTOR_PID_REMOTE_CMD_ARM          0x74U
#define MOTOR_PID_REMOTE_CMD_START        0x75U
#define MOTOR_PID_REMOTE_CMD_STOP         0x76U
#define MOTOR_PID_REMOTE_MAGIC            0x50494431UL

typedef enum
{
  MOTOR_PID_REMOTE_RESULT_OK = 0,
  MOTOR_PID_REMOTE_RESULT_BAD_FRAME = 1,
  MOTOR_PID_REMOTE_RESULT_BAD_STATE = 2,
  MOTOR_PID_REMOTE_RESULT_OUT_OF_RANGE = 3,
  MOTOR_PID_REMOTE_RESULT_NOT_ARMED = 4,
  MOTOR_PID_REMOTE_RESULT_DUPLICATE = 5,
  MOTOR_PID_REMOTE_RESULT_UNSUPPORTED = 6
} MotorPidRemoteResult;

extern volatile uint32_t g_motor_pid_remote_valid_frames;
extern volatile uint32_t g_motor_pid_remote_invalid_frames;
extern volatile uint32_t g_motor_pid_remote_rx_overflow;
extern volatile uint32_t g_motor_pid_remote_uart_errors;
extern volatile uint32_t g_motor_pid_remote_tx_dropped;
extern volatile uint8_t g_motor_pid_remote_last_command;
extern volatile uint8_t g_motor_pid_remote_last_result;
extern volatile bool g_motor_pid_remote_armed;

bool MotorPidRemote_Init(void);
void MotorPidRemote_Task(void);
void MotorPidRemote_Stop(void);
void MotorPidRemote_OnRxComplete(UART_HandleTypeDef *huart);
void MotorPidRemote_OnTxComplete(UART_HandleTypeDef *huart);
void MotorPidRemote_OnUartError(UART_HandleTypeDef *huart);
uint16_t MotorPidRemote_Crc16(const uint8_t *data, uint16_t length);

#endif /* MOTOR_PID_REMOTE_H */
