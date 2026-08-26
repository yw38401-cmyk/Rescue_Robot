/**
  ******************************************************************************
  * @file    robot_start_gate.c
  * @brief   阵营选择、RDK 确认和单次启动锁存的规则实现。
  *
  * 本文件不访问 HAL，因此所有分支都由 tests/test_robot_start_gate.c
  * 在电脑端验证。调用者必须先完成按钮消抖，再把稳定状态传入。
  ******************************************************************************
  */

#include "robot_start_gate.h"

void RobotStartGate_Init(RobotStartGate *gate)
{
  /* 上电不预选阵营，也不继承复位前的任何启动或确认状态。 */
  gate->alliance = ROBOT_ALLIANCE_NONE;
  gate->rdk_alliance_confirmed = false;
  gate->start_requested = false;
  gate->rdk_start_acknowledged = false;
  gate->start_latched = false;
  gate->faulted = false;
}

void RobotStartGate_UpdateAlliance(RobotStartGate *gate,
                                   bool red_pressed,
                                   bool blue_pressed,
                                   bool red_pressed_edge,
                                   bool blue_pressed_edge)
{
  /*
   * 故障和启动锁存后禁止改阵营。
   * 红蓝同时按下不判断“谁先按”，直接当作无效输入，避免误选。
   */
  if (gate->faulted || gate->start_requested || gate->start_latched ||
      (red_pressed && blue_pressed))
  {
    return;
  }

  if (red_pressed_edge)
  {
    /* 新选择会撤销旧的 RDK 确认，必须重新完成同阵营确认。 */
    gate->alliance = ROBOT_ALLIANCE_RED;
    gate->rdk_alliance_confirmed = false;
    gate->rdk_start_acknowledged = false;
  }
  else if (blue_pressed_edge)
  {
    /* else if 保证同一轮最多接受一个有效阵营按下沿。 */
    gate->alliance = ROBOT_ALLIANCE_BLUE;
    gate->rdk_alliance_confirmed = false;
    gate->rdk_start_acknowledged = false;
  }
}

void RobotStartGate_SetRdkConfirmation(RobotStartGate *gate,
                                       RobotAlliance alliance,
                                       bool confirmed)
{
  /* 运行中或故障后收到的确认不能重新打开启动门。 */
  if (gate->faulted || gate->start_requested || gate->start_latched)
  {
    return;
  }

  /* 只有“确认有效且两端阵营完全一致”时才保存为 true。 */
  gate->rdk_alliance_confirmed =
      confirmed &&
      (alliance != ROBOT_ALLIANCE_NONE) &&
      (alliance == gate->alliance);
}

void RobotStartGate_TryStart(RobotStartGate *gate,
                             bool start_pressed_edge,
                             bool red_pressed,
                             bool blue_pressed)
{
  /* 只响应新的按下沿；长按和重复调用不会反复启动。 */
  if (gate->faulted || gate->start_requested || gate->start_latched ||
      !start_pressed_edge)
  {
    return;
  }

  /* 即使此前已有合法阵营，当前红蓝同时按下也必须拒绝启动。 */
  if (red_pressed && blue_pressed)
  {
    return;
  }

  /* 阵营选择和 RDK 同阵营确认是接受启动的两个必要条件。 */
  if ((gate->alliance != ROBOT_ALLIANCE_NONE) &&
      gate->rdk_alliance_confirmed)
  {
    gate->start_requested = true;
  }
}

void RobotStartGate_SetRdkStartAcknowledgement(RobotStartGate *gate,
                                               RobotAlliance alliance,
                                               bool acknowledged)
{
  if (gate->faulted || gate->start_latched || !gate->start_requested)
  {
    return;
  }
  gate->rdk_start_acknowledged = acknowledged &&
      gate->rdk_alliance_confirmed &&
      (alliance != ROBOT_ALLIANCE_NONE) &&
      (alliance == gate->alliance);
  if (gate->rdk_start_acknowledged)
  {
    gate->start_latched = true;
  }
}

void RobotStartGate_EnterFault(RobotStartGate *gate)
{
  /* 故障锁止优先级最高，必须撤销一切可能允许运动的状态。 */
  gate->faulted = true;
  gate->rdk_alliance_confirmed = false;
  gate->start_requested = false;
  gate->rdk_start_acknowledged = false;
  gate->start_latched = false;
}
