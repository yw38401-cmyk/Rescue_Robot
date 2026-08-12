#ifndef MOTOR_PID_TUNING_H
#define MOTOR_PID_TUNING_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

/* 控制周期固定为10 ms；当前速度单位是“每10 ms编码器计数”。 */
#define MOTOR_PID_SAMPLE_TIME_MS                 10U
#define MOTOR_PID_RUN_TIME_MS                  5000U
#define MOTOR_PID_STALL_TIMEOUT_MS              500U
#define MOTOR_PID_STALL_MIN_PROGRESS_PERCENT     10U

/*
 * 2026-08-05架空记录在PWM160时约为5.5～6.2计数/10 ms。
 * 首轮目标保守设为4.0，仅用于架空P环起步，不是最终轮速参数。
 */
#define MOTOR_PID_TARGET_COUNTS_PER_SAMPLE       4.0f
#define MOTOR_PID_FEEDFORWARD_PWM              160.0f
#define MOTOR_PID_MAX_PWM_COUNTS                320U

/* 首轮只打开P项；Ki、Kd保持0，取得日志后再逐项调节。 */
#define MOTOR_PID_KP                              6.0f
#define MOTOR_PID_KI                              0.0f
#define MOTOR_PID_KD                              0.0f
#define MOTOR_PID_INTEGRAL_LIMIT                 40.0f
#define MOTOR_PID_CORRECTION_LIMIT              160.0f

typedef enum
{
  MOTOR_PID_WAITING_START = 0,
  MOTOR_PID_RUNNING = 1,
  MOTOR_PID_COMPLETE = 2,
  MOTOR_PID_ABORTED = 3,
  MOTOR_PID_STALL_FAULT = 4,
  MOTOR_PID_INIT_FAULT = 5
} MotorPidTuningState;

typedef struct
{
  uint16_t elapsed_ms;
  int16_t m3_speed_x100;
  int16_t m4_speed_x100;
  uint16_t m3_pwm;
  uint16_t m4_pwm;
} MotorPidLogSample;

#define MOTOR_PID_LOG_CAPACITY \
    (MOTOR_PID_RUN_TIME_MS / MOTOR_PID_SAMPLE_TIME_MS)

extern volatile MotorPidTuningState g_motor_pid_state;
extern volatile uint32_t g_motor_pid_elapsed_ms;
extern volatile uint32_t g_motor_pid_sample_count;
extern volatile int32_t g_motor_pid_m3_encoder_total;
extern volatile int32_t g_motor_pid_m4_encoder_total;
extern volatile float g_motor_pid_m3_speed;
extern volatile float g_motor_pid_m4_speed;
extern volatile float g_motor_pid_m3_error;
extern volatile float g_motor_pid_m4_error;
extern volatile uint16_t g_motor_pid_m3_pwm;
extern volatile uint16_t g_motor_pid_m4_pwm;
extern volatile uint32_t g_motor_pid_m3_invalid_transitions;
extern volatile MotorPidLogSample g_motor_pid_log[MOTOR_PID_LOG_CAPACITY];
extern volatile uint16_t g_motor_pid_log_count;
extern volatile float g_motor_pid_target;
extern volatile float g_motor_pid_m3_target;
extern volatile float g_motor_pid_m4_target;
extern volatile float g_motor_pid_feedforward_pwm;
extern volatile float g_motor_pid_kp;
extern volatile float g_motor_pid_ki;
extern volatile float g_motor_pid_kd;

bool MotorPidTuning_Init(void);
void MotorPidTuning_Task(void);
void MotorPidTuning_EmergencyStop(void);
bool MotorPidTuning_SetGains(float kp, float ki, float kd);
bool MotorPidTuning_SetTarget(float target_counts_per_sample,
                              float feedforward_pwm);
bool MotorPidTuning_SetWheelTargets(float m3_target_counts_per_sample,
                                    float m4_target_counts_per_sample,
                                    float feedforward_pwm);
bool MotorPidTuning_RequestRemoteStart(void);

#endif /* MOTOR_PID_TUNING_H */
