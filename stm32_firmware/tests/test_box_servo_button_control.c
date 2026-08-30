#include <assert.h>
#include <stdio.h>

#include "box_servo_button_control.h"

static BoxServoButtonAction Update(BoxServoButtonControl *control,
                                   bool remote,
                                   bool parked,
                                   bool center,
                                   bool increase,
                                   bool decrease,
                                   bool chord)
{
  BoxServoButtonAction action;
  BoxServoButtonControl_Update(control, remote, parked, center, increase,
                               decrease, chord, &action);
  return action;
}

int main(void)
{
  BoxServoButtonControl control;
  BoxServoButtonAction action;
  int index;

  BoxServoButtonControl_Init(&control);
  assert(!control.enabled);
  assert(control.target_ddeg == BOX_SERVO_BUTTON_CENTER_DDEG);

  /* 未先按PB3时，PB4/PB5不能意外启用舵机。 */
  action = Update(&control, true, true, false, true, false, false);
  assert(action.type == BOX_SERVO_BUTTON_ACTION_NONE);

  action = Update(&control, true, true, true, false, false, false);
  assert(action.type == BOX_SERVO_BUTTON_ACTION_SET_ANGLE);
  assert(action.target_ddeg == 1350);
  assert(action.maximum_rate_ddeg_s == BOX_SERVO_BUTTON_RATE_DDEG_S);

  action = Update(&control, true, true, false, true, false, false);
  assert(action.type == BOX_SERVO_BUTTON_ACTION_SET_ANGLE);
  assert(action.target_ddeg == 1400);
  action = Update(&control, true, true, false, false, true, false);
  assert(action.target_ddeg == 1350);

  /* 多次点按也只能停在105~162度临时实测安全窗口内。 */
  for (index = 0; index < 20; ++index)
  {
    action = Update(&control, true, true, false, true, false, false);
  }
  assert(action.target_ddeg == BOX_SERVO_BUTTON_MAX_DDEG);
  for (index = 0; index < 30; ++index)
  {
    action = Update(&control, true, true, false, false, true, false);
  }
  assert(action.target_ddeg == BOX_SERVO_BUTTON_MIN_DDEG);

  /* 底盘目标非零时立即关输出，停车后仍须重新按PB3才能启用。 */
  action = Update(&control, true, false, false, false, false, false);
  assert(action.type == BOX_SERVO_BUTTON_ACTION_DISABLE);
  action = Update(&control, true, true, false, true, false, false);
  assert(action.type == BOX_SERVO_BUTTON_ACTION_NONE);

  action = Update(&control, true, true, true, false, false, false);
  assert(action.type == BOX_SERVO_BUTTON_ACTION_SET_ANGLE);
  action = Update(&control, true, true, false, false, false, true);
  assert(action.type == BOX_SERVO_BUTTON_ACTION_DISABLE);

  /* 链路退出remote/gamepad时关闭；自主模式按键不会控制舵机。 */
  action = Update(&control, true, true, true, false, false, false);
  assert(action.type == BOX_SERVO_BUTTON_ACTION_SET_ANGLE);
  action = Update(&control, false, true, false, false, false, false);
  assert(action.type == BOX_SERVO_BUTTON_ACTION_DISABLE);
  action = Update(&control, false, true, true, true, false, false);
  assert(action.type == BOX_SERVO_BUTTON_ACTION_NONE);

  /* 同一周期PB4/PB5双沿也必须关闭，不产生方向不确定的动作。 */
  action = Update(&control, true, true, true, false, false, false);
  assert(action.type == BOX_SERVO_BUTTON_ACTION_SET_ANGLE);
  action = Update(&control, true, true, false, true, true, false);
  assert(action.type == BOX_SERVO_BUTTON_ACTION_DISABLE);

  puts("box_servo_button_control tests passed");
  return 0;
}
