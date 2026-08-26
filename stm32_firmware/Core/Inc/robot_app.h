/**
  ******************************************************************************
  * @file    robot_app.h
  * @brief   正式 STM32 机器人应用层的公开接口。
  *
  * main.c 只通过这里调用应用初始化、周期任务和紧急停车。
  * 具体 GPIO 消抖、启动门控和电机安全归零均封装在 robot_app.c 中，
  * 从而避免把用户逻辑散落到 CubeMX 自动生成文件。
  ******************************************************************************
  */

#ifndef ROBOT_APP_H
#define ROBOT_APP_H

#include <stdbool.h>

#include "robot_start_gate.h"
#include "stm32f4xx_hal.h"

/**
  * @brief 在 CubeMX 外设初始化完成后初始化机器人应用。
  * @retval HAL_OK 当前安全应用初始化成功。
  * @note  函数首先停车，再初始化底盘、按钮和启动门控。
  */
HAL_StatusTypeDef RobotApp_Init(void);

/**
  * @brief 主循环周期任务；负责按钮、启动门控和底盘安全调度。
  * @note  UART4看门狗和低压保护完成前，底盘运动许可保持关闭。
  */
void RobotApp_Task(void);

/**
  * @brief 不依赖中断地撤销启动并把全部底盘输出归零。
  * @note  Error_Handler() 进入死循环前也会调用本函数。
  */
void RobotApp_EmergencyStop(void);

/**
 * @brief 把经过正式协议校验的 RDK 阵营确认交给启动门控。
 * @param alliance RDK 确认的阵营。
 * @param confirmed true 表示 RDK 接受该阵营，false 表示撤销确认。
 * @warning 只能由未来的 UART4 完整帧校验处理函数调用，禁止把未经
 *          帧头、长度、序号和 CRC 检查的原始串口字节直接传入。
 */
void RobotApp_SetRdkAllianceConfirmation(RobotAlliance alliance, bool confirmed);

/** 主机测试/协议适配入口：提交完整校验后的启动确认。 */
void RobotApp_SetRdkStartAcknowledgement(RobotAlliance alliance,
                                         bool acknowledged);

/** @return 当前选中的阵营，未选择时返回 ROBOT_ALLIANCE_NONE。 */
RobotAlliance RobotApp_GetAlliance(void);

/** @return 是否已经接受一次合法启动按下沿。 */
bool RobotApp_IsStartLatched(void);

/** @return 应用是否已经进入故障锁止。 */
bool RobotApp_IsFaulted(void);

#endif /* ROBOT_APP_H */
