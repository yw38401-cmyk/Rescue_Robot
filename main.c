/*
 * GX-ROBO2026 / STM32F405RGT6 autonomous rescue robot main program (HAL)
 *
 * Division of work:
 *   RDK X5 + GS130W: vision, target recognition, localization/path planning.
 *   STM32F405: rule state machine, motor PID, JY901P, rescue arms and fail-safe.
 *
 * Board mapping: M3/M4 drive, encoder JP501/JP503, UART4 RDK, UART5 JY901P,
 * TIM5 software servo PWM. Generate initialization code with CubeMX; this
 * file expects the handles and pin labels listed in app_config.h.
 */

#include "app_config.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* ----------------------------- RDK protocol ----------------------------- */

#define RDK_FRAME_SIZE              12U
#define RDK_SOF_1                   0xA5U
#define RDK_SOF_2                   0x5AU

typedef enum {
    RDK_CMD_HEARTBEAT = 0x01,
    RDK_CMD_DRIVE     = 0x02,
    RDK_CMD_TARGET    = 0x03,
    RDK_CMD_EVENT     = 0x04,
    RDK_CMD_CONFIG    = 0x05,
    RDK_CMD_STOP      = 0x06
} RdkCommand;

typedef enum {
    TARGET_NONE = 0,
    TARGET_NORMAL,
    TARGET_CORE,
    TARGET_CASUALTY,
    TARGET_DANGER
} TargetType;

typedef enum {
    EVENT_LEFT_START = 1,
    EVENT_ACQUIRED,       /* Enclosed/pushed target; never means lifted. */
    EVENT_DELIVERED,
    EVENT_TARGET_LOST,
    EVENT_ALL_DONE
} RdkEvent;

enum {
    NAV_HOLD_YAW          = 1U << 0,
    NAV_OBSTACLE_AHEAD    = 1U << 1,
    NAV_IN_OWN_GOODS_ZONE = 1U << 2,
    NAV_IN_OWN_HUMAN_ZONE = 1U << 3,
    NAV_IN_ENEMY_ZONE     = 1U << 4
};

typedef enum {
    STATE_WAIT_START = 0,
    STATE_LEAVE_START,
    STATE_SEARCH_FIRST_NORMAL,
    STATE_DELIVER_FIRST_NORMAL,
    STATE_SEARCH_TARGET,
    STATE_DELIVER_TARGET,
    STATE_COLLISION_RECOVERY,
    STATE_FINISHED,
    STATE_FAULT
} RobotState;

typedef struct {
    int16_t linear_mm_s;
    int16_t angular_deg_s;
    uint8_t flags;
    uint32_t updated_ms;
} NavigationCommand;

typedef struct {
    TargetType type;
    uint8_t confidence;
    int16_t horizontal_error_permille;
    uint16_t distance_mm;
    uint8_t visible_count;
    uint32_t updated_ms;
} Perception;

/* --------------------------- Motor speed PID ---------------------------- */

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float previous_error;
    float output;
} PIDController;

typedef struct {
    int32_t last_count;
    float measured_mm_s;
    float target_mm_s;
    PIDController pid;
} WheelController;

static WheelController left_wheel;
static WheelController right_wheel;

/* ------------------------------- Globals -------------------------------- */

static volatile uint8_t rdk_rx_byte;
static volatile uint8_t imu_rx_byte;

static uint8_t rdk_frame[RDK_FRAME_SIZE];
static uint8_t rdk_index;

static uint8_t imu_frame[11];
static uint8_t imu_index;
static float imu_yaw_deg;
static bool imu_yaw_valid;

static RobotState robot_state = STATE_WAIT_START;
static RobotState state_before_recovery = STATE_SEARCH_TARGET;
static NavigationCommand nav;
static Perception perception;

static bool game_started;
static bool first_normal_delivered;
static bool carrying;
static TargetType carried_type = TARGET_NONE;
static uint8_t carried_count;
static uint8_t delivered_normal;
static uint8_t delivered_core;
static uint8_t delivered_casualty;

static uint32_t last_rdk_ms;
static uint32_t state_enter_ms;
static uint32_t last_control_ms;
static uint32_t recovery_start_ms;
static uint32_t stall_start_ms;
static int8_t recovery_turn_sign = 1;

/* Updated by main code, consumed by the 10 us TIM5 software-PWM ISR. */
static volatile uint16_t arm_left_pulse_ticks;
static volatile uint16_t arm_right_pulse_ticks;
static volatile uint16_t arm_pwm_tick;

static float battery_voltage;
static uint8_t battery_low_samples;
static uint32_t last_battery_ms;

/* CubeMX normally creates these functions. */
void SystemClock_Config(void);
static void Robot_Init(void);
static void Robot_Task(void);

/* ----------------------------- Small helpers ---------------------------- */

static int16_t ReadI16LE(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint16_t ReadU16LE(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static float ClampFloat(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static int16_t ClampI16(int32_t x, int16_t lo, int16_t hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return (int16_t)x;
}

static float WrapAngleDeg(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

static bool TimeElapsed(uint32_t now, uint32_t since, uint32_t interval)
{
    return (uint32_t)(now - since) >= interval;
}

static bool PinIsPressed(GPIO_TypeDef *port, uint16_t pin)
{
    return HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET;
}

static bool StartKeyPressedDebounced(void)
{
    static bool raw_previous;
    static bool stable;
    static uint32_t changed_ms;
    bool raw = PinIsPressed(START_KEY_GPIO_Port, START_KEY_Pin);
    uint32_t now = HAL_GetTick();

    if (raw != raw_previous) {
        raw_previous = raw;
        changed_ms = now;
    }
    if (TimeElapsed(now, changed_ms, 30U)) {
        stable = raw;
    }
    return stable;
}

static void SetState(RobotState next)
{
    robot_state = next;
    state_enter_ms = HAL_GetTick();
}

/* ---------------------------- Motor hardware ---------------------------- */

static void Motor_SetOne(bool left, int16_t pwm)
{
    GPIO_TypeDef *in1_port = left ? LEFT_IN1_GPIO_Port : RIGHT_IN1_GPIO_Port;
    GPIO_TypeDef *in2_port = left ? LEFT_IN2_GPIO_Port : RIGHT_IN2_GPIO_Port;
    uint16_t in1_pin = left ? LEFT_IN1_Pin : RIGHT_IN1_Pin;
    uint16_t in2_pin = left ? LEFT_IN2_Pin : RIGHT_IN2_Pin;
    uint32_t channel = left ? MOTOR_LEFT_PWM_CHANNEL : MOTOR_RIGHT_PWM_CHANNEL;
    uint16_t magnitude = (uint16_t)((pwm < 0) ? -pwm : pwm);

    if (magnitude > MOTOR_PWM_MAX) magnitude = MOTOR_PWM_MAX;

    if (pwm > 0) {
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
    } else if (pwm < 0) {
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
    }
    __HAL_TIM_SET_COMPARE(&MOTOR_PWM_TIM, channel, magnitude);
}

static void Drive_Stop(void)
{
    left_wheel.target_mm_s = 0.0f;
    right_wheel.target_mm_s = 0.0f;
    left_wheel.pid.integral = 0.0f;
    right_wheel.pid.integral = 0.0f;
    Motor_SetOne(true, 0);
    Motor_SetOne(false, 0);
}

static void Drive_Command(int16_t linear_mm_s, int16_t angular_deg_s)
{
    const float deg_to_rad = 0.01745329252f;
    float angular_rad_s;
    float left_target;
    float right_target;

    linear_mm_s = ClampI16(linear_mm_s, -MAX_LINEAR_MM_S, MAX_LINEAR_MM_S);
    angular_deg_s = ClampI16(angular_deg_s,
                             -MAX_ANGULAR_DEG_S, MAX_ANGULAR_DEG_S);
    angular_rad_s = (float)angular_deg_s * deg_to_rad;
    left_target = (float)linear_mm_s - angular_rad_s * WHEEL_TRACK_MM * 0.5f;
    right_target = (float)linear_mm_s + angular_rad_s * WHEEL_TRACK_MM * 0.5f;

    left_wheel.target_mm_s = ClampFloat(left_target,
                                        -MAX_WHEEL_MM_S, MAX_WHEEL_MM_S);
    right_wheel.target_mm_s = ClampFloat(right_target,
                                         -MAX_WHEEL_MM_S, MAX_WHEEL_MM_S);
}

static float PID_Update(PIDController *pid, float target, float measured, float dt)
{
    float error = target - measured;
    float derivative = (error - pid->previous_error) / dt;

    pid->integral += error * dt;
    pid->integral = ClampFloat(pid->integral, -260.0f, 260.0f);
    pid->output = pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;
    pid->output = ClampFloat(pid->output, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
    pid->previous_error = error;
    return pid->output;
}

static int32_t EncoderDelta16(TIM_HandleTypeDef *timer, int32_t *last)
{
    int32_t now = (int32_t)(uint16_t)__HAL_TIM_GET_COUNTER(timer);
    int16_t delta = (int16_t)((uint16_t)now - (uint16_t)*last);
    *last = now;
    return delta;
}

static void Motor_Control10ms(void)
{
    const float pi = 3.14159265359f;
    const float dt = (float)CONTROL_PERIOD_MS / 1000.0f;
    const float mm_per_count = (pi * WHEEL_DIAMETER_MM) /
                               ENCODER_COUNTS_PER_WHEEL_REV;
    int32_t dl = EncoderDelta16(&MOTOR_LEFT_ENCODER_TIM, &left_wheel.last_count);
    int32_t dr = EncoderDelta16(&MOTOR_RIGHT_ENCODER_TIM, &right_wheel.last_count);
    float left_output;
    float right_output;

    left_wheel.measured_mm_s = (float)dl * mm_per_count / dt;
    right_wheel.measured_mm_s = (float)dr * mm_per_count / dt;

    left_output = PID_Update(&left_wheel.pid, left_wheel.target_mm_s,
                             left_wheel.measured_mm_s, dt);
    right_output = PID_Update(&right_wheel.pid, right_wheel.target_mm_s,
                              right_wheel.measured_mm_s, dt);

    /* If one encoder counts backwards while driving forward, negate its delta
       here or reverse that encoder's A/B pins. */
    Motor_SetOne(true, (int16_t)left_output);
    Motor_SetOne(false, (int16_t)right_output);
}

/* ------------------------------ Rescue arm ------------------------------ */

static uint16_t ServoUsToTicks(uint16_t pulse_us)
{
    uint16_t ticks = (uint16_t)(pulse_us / ARM_PWM_TICK_US);
    if (ticks < 50U) ticks = 50U;
    if (ticks > 250U) ticks = 250U;
    return ticks;
}

static void Arm_Open(void)
{
    arm_left_pulse_ticks = ServoUsToTicks(ARM_LEFT_OPEN_US);
    arm_right_pulse_ticks = ServoUsToTicks(ARM_RIGHT_OPEN_US);
}

static void Arm_Close(void)
{
    arm_left_pulse_ticks = ServoUsToTicks(ARM_LEFT_CLOSE_US);
    arm_right_pulse_ticks = ServoUsToTicks(ARM_RIGHT_CLOSE_US);
}

/* TIM5 must generate an update interrupt every 10 us. The ISR produces a
   20 ms software-PWM frame on PC13/PC14 because these pins have no timer AF. */
static void Arm_SoftwarePwmISR(void)
{
    uint16_t tick = arm_pwm_tick;

    if (tick == 0U) {
        HAL_GPIO_WritePin(ARM_LEFT_GPIO_Port, ARM_LEFT_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(ARM_RIGHT_GPIO_Port, ARM_RIGHT_Pin, GPIO_PIN_SET);
    }
    if (tick == arm_left_pulse_ticks) {
        HAL_GPIO_WritePin(ARM_LEFT_GPIO_Port, ARM_LEFT_Pin, GPIO_PIN_RESET);
    }
    if (tick == arm_right_pulse_ticks) {
        HAL_GPIO_WritePin(ARM_RIGHT_GPIO_Port, ARM_RIGHT_Pin, GPIO_PIN_RESET);
    }

    tick++;
    if (tick >= ARM_PWM_FRAME_TICKS) tick = 0U;
    arm_pwm_tick = tick;
}

/* ------------------------------- JY901P --------------------------------- */

static void IMU_ParseByte(uint8_t byte)
{
    uint8_t sum = 0U;

    if (imu_index == 0U && byte != 0x55U) return;
    imu_frame[imu_index++] = byte;
    if (imu_index < sizeof(imu_frame)) return;

    imu_index = 0U;
    for (uint8_t i = 0U; i < 10U; ++i) sum = (uint8_t)(sum + imu_frame[i]);
    if (sum != imu_frame[10] || imu_frame[1] != 0x53U) return;

    /* 0x53 angle packet: yaw is bytes 6..7, -180 to +180 degrees. */
    imu_yaw_deg = (float)ReadI16LE(&imu_frame[6]) / 32768.0f * 180.0f;
    imu_yaw_valid = true;
}

/* --------------------------- RDK frame parser --------------------------- */

static uint8_t CRC8(const uint8_t *data, uint8_t length)
{
    uint8_t crc = 0x00U;
    for (uint8_t i = 0U; i < length; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U)
                                : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static bool CarryRequestIsLegal(TargetType type, uint8_t count)
{
    if (type == TARGET_NONE || type == TARGET_DANGER || count == 0U) return false;
    if (!first_normal_delivered) return type == TARGET_NORMAL && count == 1U;
    if (type == TARGET_CASUALTY) return count == 1U;
    return count <= 3U;
}

static bool CorrectOwnZoneFor(TargetType type, uint8_t flags)
{
    if ((flags & NAV_IN_ENEMY_ZONE) != 0U) return false;
    if (type == TARGET_CASUALTY) return (flags & NAV_IN_OWN_HUMAN_ZONE) != 0U;
    return (flags & NAV_IN_OWN_GOODS_ZONE) != 0U;
}

static void HandleEvent(const uint8_t *d)
{
    RdkEvent event = (RdkEvent)d[0];
    TargetType type = (TargetType)d[1];
    uint8_t count = d[2];

    switch (event) {
    case EVENT_LEFT_START:
        if (robot_state == STATE_LEAVE_START) {
            SetState(STATE_SEARCH_FIRST_NORMAL);
        }
        break;

    case EVENT_ACQUIRED:
        if (!carrying && CarryRequestIsLegal(type, count)) {
            carrying = true;
            carried_type = type;
            carried_count = count;
            Arm_Close();
            SetState(first_normal_delivered ? STATE_DELIVER_TARGET
                                            : STATE_DELIVER_FIRST_NORMAL);
        }
        break;

    case EVENT_DELIVERED:
        if (carrying && type == carried_type && count == carried_count &&
            CorrectOwnZoneFor(carried_type, nav.flags)) {
            if (carried_type == TARGET_NORMAL) delivered_normal += carried_count;
            if (carried_type == TARGET_CORE) delivered_core += carried_count;
            if (carried_type == TARGET_CASUALTY) delivered_casualty += carried_count;
            if (!first_normal_delivered && carried_type == TARGET_NORMAL &&
                carried_count == 1U) {
                first_normal_delivered = true;
            }
            carrying = false;
            carried_type = TARGET_NONE;
            carried_count = 0U;
            Arm_Open();
            SetState(STATE_SEARCH_TARGET);
        }
        break;

    case EVENT_TARGET_LOST:
        carrying = false;
        carried_type = TARGET_NONE;
        carried_count = 0U;
        Arm_Open();
        SetState(first_normal_delivered ? STATE_SEARCH_TARGET
                                        : STATE_SEARCH_FIRST_NORMAL);
        break;

    case EVENT_ALL_DONE:
        Drive_Stop();
        SetState(STATE_FINISHED);
        break;

    default:
        break;
    }
}

static void HandleRdkFrame(const uint8_t *f)
{
    const uint8_t *d = &f[4];
    uint32_t now = HAL_GetTick();

    last_rdk_ms = now;
    switch ((RdkCommand)f[3]) {
    case RDK_CMD_HEARTBEAT:
        break;

    case RDK_CMD_DRIVE:
        nav.linear_mm_s = ReadI16LE(&d[0]);
        nav.angular_deg_s = ReadI16LE(&d[2]);
        nav.flags = d[4];
        nav.updated_ms = now;
        break;

    case RDK_CMD_TARGET:
        perception.type = (TargetType)d[0];
        perception.confidence = d[1];
        perception.horizontal_error_permille = ReadI16LE(&d[2]);
        perception.distance_mm = ReadU16LE(&d[4]);
        perception.visible_count = d[6];
        perception.updated_ms = now;
        break;

    case RDK_CMD_EVENT:
        HandleEvent(d);
        break;

    case RDK_CMD_CONFIG:
        /* d[0]: team color (1 red, 2 blue), d[1]: start position (1..4).
           Store these later if the STM32 needs to show them on a display. */
        break;

    case RDK_CMD_STOP:
        Drive_Stop();
        SetState(STATE_FAULT);
        break;

    default:
        break;
    }
}

static void RDK_ParseByte(uint8_t byte)
{
    if (rdk_index == 0U && byte != RDK_SOF_1) return;
    if (rdk_index == 1U && byte != RDK_SOF_2) {
        rdk_index = (byte == RDK_SOF_1) ? 1U : 0U;
        return;
    }
    rdk_frame[rdk_index++] = byte;
    if (rdk_index < RDK_FRAME_SIZE) return;

    rdk_index = 0U;
    if (CRC8(rdk_frame, RDK_FRAME_SIZE - 1U) == rdk_frame[RDK_FRAME_SIZE - 1U]) {
        HandleRdkFrame(rdk_frame);
    }
}

/* -------------------------- Safety and state task ----------------------- */

static void Buzzer_Set(bool on)
{
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void Battery_Task(uint32_t now)
{
#if USE_BATTERY_MONITOR
    uint32_t raw;
    float low_threshold = (float)BATTERY_CELLS * BATTERY_LOW_PER_CELL_V;

    if (!TimeElapsed(now, last_battery_ms, 250U)) return;
    last_battery_ms = now;

    HAL_ADC_Start(&BATTERY_ADC);
    if (HAL_ADC_PollForConversion(&BATTERY_ADC, 2U) != HAL_OK) return;
    raw = HAL_ADC_GetValue(&BATTERY_ADC);
    HAL_ADC_Stop(&BATTERY_ADC);

    battery_voltage = ((float)raw * 3.3f / 4095.0f) * BATTERY_DIVIDER_RATIO;
    if (battery_voltage < low_threshold) {
        if (battery_low_samples < 10U) battery_low_samples++;
    } else {
        battery_low_samples = 0U;
    }

    if (game_started && battery_low_samples >= 3U &&
        robot_state != STATE_FINISHED) {
        Drive_Stop();
        SetState(STATE_FAULT);
    }
#else
    (void)now;
#endif
}

static bool RdkIsOnline(uint32_t now)
{
    return !TimeElapsed(now, last_rdk_ms, RDK_TIMEOUT_MS);
}

static bool FrontCollision(void)
{
#if USE_BUMPER_SWITCHES
    return PinIsPressed(BUMPER_LEFT_GPIO_Port, BUMPER_LEFT_Pin) ||
           PinIsPressed(BUMPER_RIGHT_GPIO_Port, BUMPER_RIGHT_Pin);
#else
    return false;
#endif
}

static void BeginCollisionRecovery(void)
{
#if USE_BUMPER_SWITCHES
    bool left_hit = PinIsPressed(BUMPER_LEFT_GPIO_Port, BUMPER_LEFT_Pin);
    bool right_hit = PinIsPressed(BUMPER_RIGHT_GPIO_Port, BUMPER_RIGHT_Pin);

    state_before_recovery = robot_state;
    recovery_turn_sign = left_hit && !right_hit ? -1 : 1;
#else
    state_before_recovery = robot_state;
    recovery_turn_sign = 1;
#endif
    recovery_start_ms = HAL_GetTick();
    SetState(STATE_COLLISION_RECOVERY);
}

static bool MotorsAreStalled(uint32_t now)
{
    bool commanded = fabsf(left_wheel.target_mm_s) > 180.0f ||
                       fabsf(right_wheel.target_mm_s) > 180.0f;
    bool not_moving = fabsf(left_wheel.measured_mm_s) < 25.0f &&
                      fabsf(right_wheel.measured_mm_s) < 25.0f;

    if (commanded && not_moving) {
        if (stall_start_ms == 0U) stall_start_ms = now;
        return TimeElapsed(now, stall_start_ms, STALL_DETECT_MS);
    }
    stall_start_ms = 0U;
    return false;
}

static bool StateAllowsDrive(void)
{
    return robot_state == STATE_LEAVE_START ||
           robot_state == STATE_SEARCH_FIRST_NORMAL ||
           robot_state == STATE_DELIVER_FIRST_NORMAL ||
           robot_state == STATE_SEARCH_TARGET ||
           robot_state == STATE_DELIVER_TARGET;
}

static void ApplyNavigationCommand(uint32_t now)
{
    static bool yaw_hold_active;
    static float yaw_reference_deg;
    int16_t v = nav.linear_mm_s;
    int16_t w = nav.angular_deg_s;

    if (!StateAllowsDrive() ||
        TimeElapsed(now, nav.updated_ms, MOTION_COMMAND_TIMEOUT_MS)) {
        Drive_Stop();
        return;
    }

    /* Never obey a forward command into an obstacle, danger target or the
       opponent's safety zone. RDK should turn away after this stop. */
    if ((nav.flags & (NAV_OBSTACLE_AHEAD | NAV_IN_ENEMY_ZONE)) != 0U && v > 0) {
        v = 0;
    }
    if (perception.type == TARGET_DANGER && perception.confidence >= 70U &&
        perception.distance_mm > 0U && perception.distance_mm < 300U && v > 0) {
        v = 0;
    }

    /* Before the first score, reject pursuit of every non-normal target. */
    if (!first_normal_delivered && perception.confidence >= 70U &&
        perception.type != TARGET_NONE && perception.type != TARGET_NORMAL &&
        robot_state == STATE_SEARCH_FIRST_NORMAL && v > 0) {
        v = 0;
    }

    /* JY901P corrects slow heading drift only when RDK explicitly requests
       straight-line holding. A genuine turn command always has priority. */
    if ((nav.flags & NAV_HOLD_YAW) != 0U && imu_yaw_valid &&
        abs(w) <= 5 && abs(v) >= 50) {
        float yaw_error;
        int16_t correction;
        if (!yaw_hold_active) {
            yaw_reference_deg = imu_yaw_deg;
            yaw_hold_active = true;
        }
        yaw_error = WrapAngleDeg(yaw_reference_deg - imu_yaw_deg);
        correction = (int16_t)ClampFloat(2.2f * yaw_error, -65.0f, 65.0f);
        w = ClampI16((int32_t)w + correction,
                     -MAX_ANGULAR_DEG_S, MAX_ANGULAR_DEG_S);
    } else {
        yaw_hold_active = false;
    }

    Drive_Command(v, w);
}

static void Robot_Task(void)
{
    uint32_t now = HAL_GetTick();
    static bool previous_start_key;
    bool start_key = StartKeyPressedDebounced();

    Battery_Task(now);

    if (start_key && !previous_start_key && robot_state == STATE_WAIT_START &&
        RdkIsOnline(now)) {
        game_started = true;
        Arm_Open();
        SetState(STATE_LEAVE_START);
    }
    previous_start_key = start_key;

    if (game_started && robot_state != STATE_FINISHED &&
        robot_state != STATE_FAULT && !RdkIsOnline(now)) {
        Drive_Stop();
        SetState(STATE_FAULT);
    }

    if (StateAllowsDrive() && FrontCollision()) {
        BeginCollisionRecovery();
    }

    if (StateAllowsDrive() && MotorsAreStalled(now)) {
        BeginCollisionRecovery();
        stall_start_ms = 0U;
    }

    if (robot_state == STATE_COLLISION_RECOVERY) {
        uint32_t elapsed = now - recovery_start_ms;
        if (elapsed < 280U) {
            Drive_Command(-220, 0);
        } else if (elapsed < COLLISION_RECOVER_MS) {
            Drive_Command(0, (int16_t)(recovery_turn_sign * 150));
        } else {
            Drive_Stop();
            SetState(state_before_recovery);
        }
    } else {
        ApplyNavigationCommand(now);
    }

    if (TimeElapsed(now, last_control_ms, CONTROL_PERIOD_MS)) {
        last_control_ms += CONTROL_PERIOD_MS;
        if ((uint32_t)(now - last_control_ms) > CONTROL_PERIOD_MS) {
            last_control_ms = now;
        }
        Motor_Control10ms();
    }

    /* Fault pattern: 250 ms on / 250 ms off. */
    Buzzer_Set(robot_state == STATE_FAULT && ((now / 250U) & 1U) == 0U);
}

/* ----------------------------- HAL callbacks ---------------------------- */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &RDK_UART) {
        RDK_ParseByte(rdk_rx_byte);
        HAL_UART_Receive_IT(&RDK_UART, (uint8_t *)&rdk_rx_byte, 1U);
    } else if (huart == &IMU_UART) {
        IMU_ParseByte(imu_rx_byte);
        HAL_UART_Receive_IT(&IMU_UART, (uint8_t *)&imu_rx_byte, 1U);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &RDK_UART) {
        __HAL_UART_CLEAR_OREFLAG(&RDK_UART);
        HAL_UART_Receive_IT(&RDK_UART, (uint8_t *)&rdk_rx_byte, 1U);
    } else if (huart == &IMU_UART) {
        __HAL_UART_CLEAR_OREFLAG(&IMU_UART);
        HAL_UART_Receive_IT(&IMU_UART, (uint8_t *)&imu_rx_byte, 1U);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &ARM_SOFT_PWM_TIM) {
        Arm_SoftwarePwmISR();
    }
}

/* ------------------------------ Startup --------------------------------- */

static void Robot_Init(void)
{
    memset(&left_wheel, 0, sizeof(left_wheel));
    memset(&right_wheel, 0, sizeof(right_wheel));
    left_wheel.pid.kp = SPEED_KP;
    left_wheel.pid.ki = SPEED_KI;
    left_wheel.pid.kd = SPEED_KD;
    right_wheel.pid.kp = SPEED_KP;
    right_wheel.pid.ki = SPEED_KI;
    right_wheel.pid.kd = SPEED_KD;

    HAL_TIM_PWM_Start(&MOTOR_PWM_TIM, MOTOR_LEFT_PWM_CHANNEL);
    HAL_TIM_PWM_Start(&MOTOR_PWM_TIM, MOTOR_RIGHT_PWM_CHANNEL);
    HAL_TIM_Encoder_Start(&MOTOR_LEFT_ENCODER_TIM, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&MOTOR_RIGHT_ENCODER_TIM, TIM_CHANNEL_ALL);

    HAL_GPIO_WritePin(ARM_LEFT_GPIO_Port, ARM_LEFT_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ARM_RIGHT_GPIO_Port, ARM_RIGHT_Pin, GPIO_PIN_RESET);
    Arm_Open();
    HAL_TIM_Base_Start_IT(&ARM_SOFT_PWM_TIM);

    left_wheel.last_count = (int32_t)(uint16_t)
                            __HAL_TIM_GET_COUNTER(&MOTOR_LEFT_ENCODER_TIM);
    right_wheel.last_count = (int32_t)(uint16_t)
                             __HAL_TIM_GET_COUNTER(&MOTOR_RIGHT_ENCODER_TIM);

    Drive_Stop();
    Buzzer_Set(false);

    last_rdk_ms = HAL_GetTick();
    last_control_ms = HAL_GetTick();
    HAL_UART_Receive_IT(&RDK_UART, (uint8_t *)&rdk_rx_byte, 1U);
    HAL_UART_Receive_IT(&IMU_UART, (uint8_t *)&imu_rx_byte, 1U);
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_ADC1_Init();
    MX_UART4_Init();
    MX_UART5_Init();
    MX_TIM1_Init();
    MX_TIM3_Init();
    MX_TIM5_Init();
    MX_TIM8_Init();

    Robot_Init();

    while (1) {
        Robot_Task();
    }
}

/*
 * Keep the SystemClock_Config() generated by CubeMX below this point, or keep
 * CubeMX's original function in the project. Do not copy a clock tree from a
 * different F405 board.
 */
