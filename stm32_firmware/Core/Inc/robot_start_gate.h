/**
  ******************************************************************************
  * @file    robot_start_gate.h
  * @brief   与 STM32 HAL 无关的阵营选择和安全启动门控。
  *
  * 该模块只处理规则状态，不直接读取 GPIO，也不直接启动电机：
  * 1. 红/蓝方只能在启动前选择；
  * 2. 红蓝同时按下是无效输入；
  * 3. RDK 必须确认与 STM32 相同的阵营；
  * 4. 启动只锁存一次；
  * 5. 进入故障后不能靠按钮恢复运行。
  *
  * 因为不依赖硬件，本模块可以在电脑上进行完整单元测试。
  ******************************************************************************
  */

#ifndef ROBOT_START_GATE_H
#define ROBOT_START_GATE_H

#include <stdbool.h>

/** 比赛阵营编码；0 专门表示尚未选择。 */
typedef enum
{
  ROBOT_ALLIANCE_NONE = 0,
  ROBOT_ALLIANCE_RED = 1,
  ROBOT_ALLIANCE_BLUE = 2
} RobotAlliance;

/** 启动门控保存的全部状态。 */
typedef struct
{
  /** 当前由外接按钮选中的阵营。 */
  RobotAlliance alliance;
  /** RDK 是否已经确认与 STM32 相同的阵营。 */
  bool rdk_alliance_confirmed;
  /** 有效启动沿是否已经被接受；一旦置位，本轮不再响应按钮。 */
  bool start_requested;
  /** RDK是否已对本次启动请求返回匹配确认。 */
  bool rdk_start_acknowledged;
  /** 完整启动握手是否已经锁存。 */
  bool start_latched;
  /** 是否已进入不可由普通按钮恢复的故障状态。 */
  bool faulted;
} RobotStartGate;

/**
  * @brief 复位启动门控为“未选阵营、未启动、无故障”。
  * @param gate 要初始化的门控对象。
  */
void RobotStartGate_Init(RobotStartGate *gate);

/**
  * @brief 根据红蓝按钮的稳定状态和按下沿更新阵营。
  * @note  红蓝同时按下、已经启动或已经故障时不会修改阵营。
  */
void RobotStartGate_UpdateAlliance(RobotStartGate *gate,
                                   bool red_pressed,
                                   bool blue_pressed,
                                   bool red_pressed_edge,
                                   bool blue_pressed_edge);

/**
  * @brief 保存经过正式 UART4 协议校验后的 RDK 阵营确认结果。
  * @note  阵营不一致、未选择阵营、已启动或故障时都不会确认成功。
  */
void RobotStartGate_SetRdkConfirmation(RobotStartGate *gate,
                                       RobotAlliance alliance,
                                       bool confirmed);

/**
  * @brief 尝试接受一次启动按下沿。
  * @note  只有阵营有效、RDK 已确认且红蓝未同时按下时才锁存启动。
  */
void RobotStartGate_TryStart(RobotStartGate *gate,
                             bool start_pressed_edge,
                             bool red_pressed,
                             bool blue_pressed);

/** 只有已经请求启动后，匹配的RDK确认才会最终锁存运行。 */
void RobotStartGate_SetRdkStartAcknowledgement(RobotStartGate *gate,
                                               RobotAlliance alliance,
                                               bool acknowledged);

/**
  * @brief 进入故障锁止，同时撤销启动和 RDK 确认。
  */
void RobotStartGate_EnterFault(RobotStartGate *gate);

#endif /* ROBOT_START_GATE_H */
