#ifndef BOX_SERVO_BUTTON_CONTROL_H
#define BOX_SERVO_BUTTON_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 正式遥控模式下的方框舵机实体按键逻辑。
 * 本模块不访问GPIO和HAL，只把已经消抖的按键事件转换为舵机动作，
 * 便于在电脑端完整验证限位、停车门控和失联关闭行为。
 */
#define BOX_SERVO_BUTTON_MIN_DDEG              1050
#define BOX_SERVO_BUTTON_CENTER_DDEG           1350
#define BOX_SERVO_BUTTON_MAX_DDEG              1620
#define BOX_SERVO_BUTTON_STEP_DDEG                50
#define BOX_SERVO_BUTTON_RATE_DDEG_S             100U

typedef enum
{
  BOX_SERVO_BUTTON_ACTION_NONE = 0,
  BOX_SERVO_BUTTON_ACTION_SET_ANGLE = 1,
  BOX_SERVO_BUTTON_ACTION_DISABLE = 2
} BoxServoButtonActionType;

typedef struct
{
  bool enabled;
  int16_t target_ddeg;
} BoxServoButtonControl;

typedef struct
{
  BoxServoButtonActionType type;
  int16_t target_ddeg;
  uint16_t maximum_rate_ddeg_s;
} BoxServoButtonAction;

void BoxServoButtonControl_Init(BoxServoButtonControl *control);

void BoxServoButtonControl_Update(BoxServoButtonControl *control,
                                  bool remote_control_active,
                                  bool chassis_parked,
                                  bool center_pressed_edge,
                                  bool increase_pressed_edge,
                                  bool decrease_pressed_edge,
                                  bool disable_chord_pressed,
                                  BoxServoButtonAction *action);

#endif
