/*
 * 启动门控纯逻辑单元测试。
 * 每个测试函数对应一组比赛启动规则；assert 失败会让测试立即返回失败。
 * 本文件只在电脑上由 run_host_tests.ps1 编译，不加入 STM32 固件。
 */

#include <assert.h>
#include <stdbool.h>
#include <stdio.h>

#include "robot_start_gate.h"

static void TestStartRequiresAllianceAndMatchingConfirmation(void)
{
  RobotStartGate gate;

  /* 未选阵营时拒绝启动。 */
  RobotStartGate_Init(&gate);
  RobotStartGate_TryStart(&gate, true, false, false);
  assert(!gate.start_latched);

  RobotStartGate_UpdateAlliance(&gate, true, false, true, false);
  assert(gate.alliance == ROBOT_ALLIANCE_RED);

  /* RDK 确认蓝方而 STM32 选择红方时仍拒绝启动。 */
  RobotStartGate_SetRdkConfirmation(&gate, ROBOT_ALLIANCE_BLUE, true);
  RobotStartGate_TryStart(&gate, true, false, false);
  assert(!gate.start_latched);

  /* 按键只产生请求；RDK匹配确认后才允许锁存。 */
  RobotStartGate_SetRdkConfirmation(&gate, ROBOT_ALLIANCE_RED, true);
  RobotStartGate_TryStart(&gate, true, false, false);
  assert(gate.start_requested);
  assert(!gate.start_latched);
  RobotStartGate_SetRdkStartAcknowledgement(&gate,
                                            ROBOT_ALLIANCE_RED,
                                            true);
  assert(gate.start_latched);
}

static void TestLastValidAllianceWinsAndResetsConfirmation(void)
{
  RobotStartGate gate;

  /* 从红方改选蓝方时，新选择覆盖旧选择并撤销旧确认。 */
  RobotStartGate_Init(&gate);
  RobotStartGate_UpdateAlliance(&gate, true, false, true, false);
  RobotStartGate_SetRdkConfirmation(&gate, ROBOT_ALLIANCE_RED, true);
  assert(gate.rdk_alliance_confirmed);

  RobotStartGate_UpdateAlliance(&gate, false, true, false, true);
  assert(gate.alliance == ROBOT_ALLIANCE_BLUE);
  assert(!gate.rdk_alliance_confirmed);
}

static void TestSimultaneousAllianceButtonsAreIgnoredAndInhibitStart(void)
{
  RobotStartGate gate;

  /* 已有红方选择时同时按红蓝，不改变阵营，也不允许启动。 */
  RobotStartGate_Init(&gate);
  RobotStartGate_UpdateAlliance(&gate, true, false, true, false);
  RobotStartGate_SetRdkConfirmation(&gate, ROBOT_ALLIANCE_RED, true);

  RobotStartGate_UpdateAlliance(&gate, true, true, false, true);
  assert(gate.alliance == ROBOT_ALLIANCE_RED);
  assert(gate.rdk_alliance_confirmed);

  RobotStartGate_TryStart(&gate, true, true, true);
  assert(!gate.start_latched);
}

static void TestLatchedStartAndFaultCannotBeChangedByButtons(void)
{
  RobotStartGate gate;

  /* 启动锁存后蓝方按键不能改变阵营。 */
  RobotStartGate_Init(&gate);
  RobotStartGate_UpdateAlliance(&gate, true, false, true, false);
  RobotStartGate_SetRdkConfirmation(&gate, ROBOT_ALLIANCE_RED, true);
  RobotStartGate_TryStart(&gate, true, false, false);
  RobotStartGate_SetRdkStartAcknowledgement(&gate,
                                            ROBOT_ALLIANCE_RED,
                                            true);
  assert(gate.start_latched);

  RobotStartGate_UpdateAlliance(&gate, false, true, false, true);
  assert(gate.alliance == ROBOT_ALLIANCE_RED);

  /* 故障会撤销启动和确认，普通按钮不能解除故障。 */
  RobotStartGate_EnterFault(&gate);
  assert(gate.faulted);
  assert(!gate.start_latched);
  assert(!gate.start_requested);
  assert(!gate.rdk_alliance_confirmed);

  RobotStartGate_SetRdkConfirmation(&gate, ROBOT_ALLIANCE_RED, true);
  RobotStartGate_TryStart(&gate, true, false, false);
  assert(!gate.start_latched);
}

int main(void)
{
  TestStartRequiresAllianceAndMatchingConfirmation();
  TestLastValidAllianceWinsAndResetsConfirmation();
  TestSimultaneousAllianceButtonsAreIgnoredAndInhibitStart();
  TestLatchedStartAndFaultCannotBeChangedByButtons();

  puts("robot_start_gate tests passed");
  return 0;
}
