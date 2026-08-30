#include "box_servo_button_control.h"

#include <stddef.h>

static void ClearAction(BoxServoButtonAction *action)
{
  action->type = BOX_SERVO_BUTTON_ACTION_NONE;
  action->target_ddeg = 0;
  action->maximum_rate_ddeg_s = 0U;
}

static void RequestDisable(BoxServoButtonControl *control,
                           BoxServoButtonAction *action)
{
  control->enabled = false;
  action->type = BOX_SERVO_BUTTON_ACTION_DISABLE;
}

static void RequestAngle(BoxServoButtonControl *control,
                         int16_t target_ddeg,
                         BoxServoButtonAction *action)
{
  control->enabled = true;
  control->target_ddeg = target_ddeg;
  action->type = BOX_SERVO_BUTTON_ACTION_SET_ANGLE;
  action->target_ddeg = target_ddeg;
  action->maximum_rate_ddeg_s = BOX_SERVO_BUTTON_RATE_DDEG_S;
}

void BoxServoButtonControl_Init(BoxServoButtonControl *control)
{
  if (control == NULL) { return; }
  control->enabled = false;
  control->target_ddeg = BOX_SERVO_BUTTON_CENTER_DDEG;
}

void BoxServoButtonControl_Update(BoxServoButtonControl *control,
                                  bool remote_control_active,
                                  bool chassis_parked,
                                  bool center_pressed_edge,
                                  bool increase_pressed_edge,
                                  bool decrease_pressed_edge,
                                  bool disable_chord_pressed,
                                  BoxServoButtonAction *action)
{
  int16_t next_target;

  if ((control == NULL) || (action == NULL)) { return; }
  ClearAction(action);

  /* 离开遥控、底盘开始运动或双键急停时，必须立即撤销方框PWM。 */
  if (!remote_control_active || !chassis_parked || disable_chord_pressed)
  {
    if (control->enabled || disable_chord_pressed)
    {
      RequestDisable(control, action);
    }
    return;
  }

  /* PB4与PB5若在同一消抖周期都出现按下沿，也按关闭处理。 */
  if (increase_pressed_edge && decrease_pressed_edge)
  {
    RequestDisable(control, action);
    return;
  }

  /* PB3是唯一启用入口：先回到电气中位，再允许逐格调整。 */
  if (center_pressed_edge)
  {
    RequestAngle(control, BOX_SERVO_BUTTON_CENTER_DDEG, action);
    return;
  }

  if (!control->enabled) { return; }

  if (increase_pressed_edge)
  {
    next_target = (int16_t)(control->target_ddeg +
                            BOX_SERVO_BUTTON_STEP_DDEG);
    if (next_target > BOX_SERVO_BUTTON_MAX_DDEG)
    {
      next_target = BOX_SERVO_BUTTON_MAX_DDEG;
    }
    RequestAngle(control, next_target, action);
  }
  else if (decrease_pressed_edge)
  {
    next_target = (int16_t)(control->target_ddeg -
                            BOX_SERVO_BUTTON_STEP_DDEG);
    if (next_target < BOX_SERVO_BUTTON_MIN_DDEG)
    {
      next_target = BOX_SERVO_BUTTON_MIN_DDEG;
    }
    RequestAngle(control, next_target, action);
  }
}
