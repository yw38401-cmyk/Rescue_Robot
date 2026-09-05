#include "servo_controller.h"

#include "main.h"
#include "tim.h"

#include <stddef.h>

#define SERVO_FRAME_US               20000U
#define SERVO_ELECTRICAL_MIN_US        500U
#define SERVO_ELECTRICAL_SPAN_US      2000U
#define SERVO_ELECTRICAL_SPAN_DDEG    2700U

typedef struct
{
  volatile bool enabled;
  int32_t current_mdeg;
  int32_t target_mdeg;
  uint16_t maximum_rate_ddeg_s;
  volatile uint16_t pulse_us;
} ServoChannel;

static ServoChannel box_channel;
static ServoChannel camera_channel;
static bool timer_running;
static uint32_t last_task_ms;
static uint16_t frame_box_pulse_us;
static uint16_t frame_camera_pulse_us;
static bool frame_box_enabled;
static bool frame_camera_enabled;

typedef enum
{
  SERVO_TIMER_FIRST_EDGE = 0,
  SERVO_TIMER_SECOND_EDGE = 1,
  SERVO_TIMER_FRAME_START = 2
} ServoTimerEvent;

static volatile ServoTimerEvent next_timer_event;

static void OutputsLow(void)
{
  HAL_GPIO_WritePin(SERVO_1_GPIO_Port, SERVO_1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(SERVO_2_GPIO_Port, SERVO_2_Pin, GPIO_PIN_RESET);
}

static uint16_t AngleMilliDegToPulseUs(int32_t angle_mdeg)
{
  uint32_t angle_ddeg;
  uint32_t pulse_us;

  if (angle_mdeg < (SERVO_COMMISSION_MIN_DDEG * 100L))
  {
    angle_mdeg = SERVO_COMMISSION_MIN_DDEG * 100L;
  }
  if (angle_mdeg > (SERVO_COMMISSION_MAX_DDEG * 100L))
  {
    angle_mdeg = SERVO_COMMISSION_MAX_DDEG * 100L;
  }
  angle_ddeg = (uint32_t)((angle_mdeg + 50L) / 100L);
  pulse_us = SERVO_ELECTRICAL_MIN_US +
      (angle_ddeg * SERVO_ELECTRICAL_SPAN_US +
       (SERVO_ELECTRICAL_SPAN_DDEG / 2U)) /
      SERVO_ELECTRICAL_SPAN_DDEG;
  return (uint16_t)pulse_us;
}

static void ChannelInit(ServoChannel *channel)
{
  channel->enabled = false;
  channel->current_mdeg = SERVO_CENTER_DDEG * 100L;
  channel->target_mdeg = SERVO_CENTER_DDEG * 100L;
  channel->maximum_rate_ddeg_s = SERVO_MIN_RATE_DDEG_S;
  channel->pulse_us = AngleMilliDegToPulseUs(
      channel->current_mdeg);
}

static void UpdateChannel(ServoChannel *channel, uint32_t elapsed_ms)
{
  int32_t maximum_step_mdeg;
  int32_t error_mdeg;

  if (!channel->enabled) { return; }
  maximum_step_mdeg = (int32_t)channel->maximum_rate_ddeg_s *
      (int32_t)elapsed_ms / 10L;
  if (maximum_step_mdeg < 1L) { maximum_step_mdeg = 1L; }
  error_mdeg = channel->target_mdeg - channel->current_mdeg;
  if (error_mdeg > maximum_step_mdeg)
  {
    channel->current_mdeg += maximum_step_mdeg;
  }
  else if (error_mdeg < -maximum_step_mdeg)
  {
    channel->current_mdeg -= maximum_step_mdeg;
  }
  else
  {
    channel->current_mdeg = channel->target_mdeg;
  }
  channel->pulse_us = AngleMilliDegToPulseUs(
      channel->current_mdeg);
}

static void ScheduleIntervalUs(uint16_t interval_us)
{
  if (interval_us == 0U) { interval_us = 1U; }
  __HAL_TIM_SET_AUTORELOAD(&htim6, (uint32_t)interval_us - 1U);
  __HAL_TIM_SET_COUNTER(&htim6, 0U);
}

static void StartFrame(void)
{
  uint16_t first_edge_us;

  frame_box_enabled = box_channel.enabled;
  frame_camera_enabled = camera_channel.enabled;
  frame_box_pulse_us = box_channel.pulse_us;
  frame_camera_pulse_us = camera_channel.pulse_us;
  OutputsLow();
  if (frame_box_enabled)
  {
    HAL_GPIO_WritePin(SERVO_1_GPIO_Port, SERVO_1_Pin, GPIO_PIN_SET);
  }
  if (frame_camera_enabled)
  {
    HAL_GPIO_WritePin(SERVO_2_GPIO_Port, SERVO_2_Pin, GPIO_PIN_SET);
  }

  if (frame_box_enabled && frame_camera_enabled)
  {
    first_edge_us = (frame_box_pulse_us < frame_camera_pulse_us) ?
        frame_box_pulse_us : frame_camera_pulse_us;
  }
  else if (frame_box_enabled) { first_edge_us = frame_box_pulse_us; }
  else { first_edge_us = frame_camera_pulse_us; }
  next_timer_event = SERVO_TIMER_FIRST_EDGE;
  ScheduleIntervalUs(first_edge_us);
}

static ServoChannel *FindChannel(uint8_t actuator_id)
{
  if (actuator_id == SERVO_ACTUATOR_BOX) { return &box_channel; }
  if (actuator_id == SERVO_ACTUATOR_CAMERA) { return &camera_channel; }
  return NULL;
}

HAL_StatusTypeDef ServoController_Init(void)
{
  OutputsLow();
  ChannelInit(&box_channel);
  ChannelInit(&camera_channel);
  timer_running = false;
  last_task_ms = HAL_GetTick();
  return HAL_OK;
}

void ServoController_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed_ms = now - last_task_ms;
  if (elapsed_ms == 0U) { return; }
  last_task_ms = now;
  UpdateChannel(&box_channel, elapsed_ms);
  UpdateChannel(&camera_channel, elapsed_ms);
}

bool ServoController_SetCommand(uint8_t actuator_id,
                                uint8_t control_mode,
                                int16_t target_ddeg,
                                uint16_t maximum_rate_ddeg_s)
{
  ServoChannel *channel = FindChannel(actuator_id);
  if (channel == NULL) { return false; }

  if (control_mode == SERVO_CONTROL_DISABLE)
  {
    channel->enabled = false;
    if (actuator_id == SERVO_ACTUATOR_BOX)
    {
      HAL_GPIO_WritePin(SERVO_1_GPIO_Port, SERVO_1_Pin, GPIO_PIN_RESET);
    }
    else
    {
      HAL_GPIO_WritePin(SERVO_2_GPIO_Port, SERVO_2_Pin, GPIO_PIN_RESET);
    }
    if (!box_channel.enabled && !camera_channel.enabled)
    {
      if (timer_running)
      {
        (void)HAL_TIM_Base_Stop_IT(&htim6);
        timer_running = false;
      }
      OutputsLow();
    }
    return true;
  }
  if ((control_mode != SERVO_CONTROL_ANGLE) ||
      (target_ddeg < SERVO_COMMISSION_MIN_DDEG) ||
      (target_ddeg > SERVO_COMMISSION_MAX_DDEG) ||
      (maximum_rate_ddeg_s < SERVO_MIN_RATE_DDEG_S) ||
      (maximum_rate_ddeg_s > SERVO_MAX_RATE_DDEG_S))
  {
    return false;
  }

  channel->target_mdeg = (int32_t)target_ddeg * 100L;
  channel->maximum_rate_ddeg_s = maximum_rate_ddeg_s;
  channel->enabled = true;
  if (!timer_running)
  {
    StartFrame();
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
    {
      channel->enabled = false;
      OutputsLow();
      return false;
    }
    timer_running = true;
  }
  return true;
}

void ServoController_DisableAll(void)
{
  box_channel.enabled = false;
  camera_channel.enabled = false;
  if (timer_running)
  {
    (void)HAL_TIM_Base_Stop_IT(&htim6);
    timer_running = false;
  }
  OutputsLow();
}

void ServoController_EmergencyStop(void)
{
  ServoController_DisableAll();
}

void ServoController_OnTimerTick(TIM_HandleTypeDef *timer)
{
  uint16_t first_edge_us;
  uint16_t second_edge_us;
  if ((timer == NULL) || (timer->Instance != TIM6)) { return; }

  if (next_timer_event == SERVO_TIMER_FRAME_START)
  {
    StartFrame();
    return;
  }

  first_edge_us = frame_box_pulse_us;
  second_edge_us = frame_camera_pulse_us;
  if (frame_camera_enabled &&
      (!frame_box_enabled || (frame_camera_pulse_us < frame_box_pulse_us)))
  {
    first_edge_us = frame_camera_pulse_us;
    second_edge_us = frame_box_pulse_us;
  }

  if (next_timer_event == SERVO_TIMER_FIRST_EDGE)
  {
    if (frame_box_enabled && (frame_box_pulse_us == first_edge_us))
    {
      HAL_GPIO_WritePin(SERVO_1_GPIO_Port, SERVO_1_Pin, GPIO_PIN_RESET);
    }
    if (frame_camera_enabled && (frame_camera_pulse_us == first_edge_us))
    {
      HAL_GPIO_WritePin(SERVO_2_GPIO_Port, SERVO_2_Pin, GPIO_PIN_RESET);
    }
    if (frame_box_enabled && frame_camera_enabled &&
        (frame_box_pulse_us != frame_camera_pulse_us))
    {
      next_timer_event = SERVO_TIMER_SECOND_EDGE;
      ScheduleIntervalUs((uint16_t)(second_edge_us - first_edge_us));
    }
    else
    {
      next_timer_event = SERVO_TIMER_FRAME_START;
      ScheduleIntervalUs((uint16_t)(SERVO_FRAME_US - first_edge_us));
    }
    return;
  }

  OutputsLow();
  next_timer_event = SERVO_TIMER_FRAME_START;
  ScheduleIntervalUs((uint16_t)(SERVO_FRAME_US - second_edge_us));
}

void ServoController_GetStatus(ServoControllerStatus *status)
{
  if (status == NULL) { return; }
  status->box_enabled = box_channel.enabled;
  status->camera_enabled = camera_channel.enabled;
  status->box_current_ddeg = (int16_t)((box_channel.current_mdeg + 50L) / 100L);
  status->camera_current_ddeg = (int16_t)(
      (camera_channel.current_mdeg + 50L) / 100L);
  status->box_target_ddeg = (int16_t)(box_channel.target_mdeg / 100L);
  status->camera_target_ddeg = (int16_t)(camera_channel.target_mdeg / 100L);
}
