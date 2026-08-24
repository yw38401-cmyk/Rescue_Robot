# 整改交接资料索引

本目录集中保存当前智能救援机器人项目的对话背景、仓库检查结果和新对话启动材料。

## 目录结构

```text
rectification_handoff/
├── README.md
├── 01_conversation/
│   └── conversation_summary.md
├── 02_audit/
│   └── repository_audit_rectification_handoff.md
├── 03_new_dialog/
│   └── new_dialog_prompt.md
└── 04_chassis_pid_imu/
    ├── chassis_pid_imu_dialog_handoff_20260819.md
    └── chassis_pid_imu_dialog_handoff_20260824.md
```

## 阅读顺序

1. `01_conversation/conversation_summary.md`
   - 了解机械、电池、舵机、按钮、CubeMX 和 GitHub 操作的完整讨论背景。
2. `02_audit/repository_audit_rectification_handoff.md`
   - 查看 P0/P1/P2 问题、整改顺序、验收标准和安全要求。
3. `04_chassis_pid_imu/chassis_pid_imu_dialog_handoff_20260824.md`
   - 当前最新底盘三环PID、板载IMU、Mode72电脑遥控、Mode75路线、Mode76倒车左转、实车结论和调教收尾清单。
   - `chassis_pid_imu_dialog_handoff_20260819.md`保留为更早阶段历史参考。
4. `03_new_dialog/new_dialog_prompt.md`
   - 复制其中的当前任务文本，在新的Codex对话中继续底盘全量升级。

## 其他相关文件

- `../overall_vehicle_design.md`：整车总体设计方案。
- `../chassis_control_algorithm_baseline.md`：当前底盘已用算法、待实现算法、STM32/RDK职责和无视觉阶段实施顺序。
- `../current_development_status.md`：当前正式代码与实车验证状态。
- `../test_record.md`：当前静态检查与实车测试记录。
- `../../AGENTS.md`：项目协作规则和完成标准。

## 当前最优先事项

本目录保存的是2026-07整改交接快照，其中“正式工程为空应用”等描述已经过时。当前状态统一查看`../current_development_status.md`和`../test_record.md`。

当前暂不展开视觉。底盘优先按`../chassis_control_algorithm_baseline.md`执行：逐轮PWM域辨识、纯前馈、固定PI和混合测速验证已完成；Mode 42修复换向采样时间错误，Mode 43/44确认当前地面可靠规划下限取6。粗糙表面延后到比赛参数冻结前补测；当前接入S形启停和距离闭环，再做滑移参数标定、UART4版本化遥测、RDK相对位姿和基础NMPC。电压补偿和强化学习暂缓；通信看门狗、低压保护和IWDG完成前，正式应用继续锁止底盘运动许可。

当前继续对话必须优先查看`04_chassis_pid_imu/chassis_pid_imu_dialog_handoff_20260824.md`；其中已经包含用户沟通习惯、RDK地址、最新记录中的Mode72部署、Mode76回切要求、关键HEX和底盘调教结束条件。
