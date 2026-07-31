# 新对话启动任务

## 使用方法

在新的 Codex 对话中打开仓库 `G:\rescue robot`，然后复制下面的任务内容。

## 建议任务文本

> 请先阅读 `AGENTS.md`、`docs/rectification_handoff/README.md`、`docs/rectification_handoff/01_conversation/conversation_summary.md`、`docs/rectification_handoff/02_audit/repository_audit_rectification_handoff.md`、`docs/overall_vehicle_design.md` 和 `docs/test_record.md`。
>
> 这是智能救援机器人项目。请按照整改交接文档从 P0 开始。第一阶段只整改正式 STM32 工程边界，不要同时开发 RDK 视觉：
>
> 1. 检查当前 `stm32_firmware`、根目录旧 `main.c/app_config.h` 和历史 `saved_versions/stm32_migration_20260716_215506` 的差异。
> 2. 以历史 `robot_app.c` 为参考，把经过复核的机器人应用安全迁入 `stm32_firmware/Core`，保留 CubeMX `USER CODE` 结构。
> 3. 将按钮更新为 PB3 一键启动、PB4 红方、PB5 蓝方，全部低有效并使用非阻塞消抖。
> 4. 实现红蓝互斥、同时按下无效、未选阵营禁止启动、启动后锁定、启动键只响应一次按下沿。
> 5. 应用初始化失败、RDK 失联、指令超时或故障时必须停车。
> 6. 把应用模块加入 Keil 工程，并执行可用的编译或静态检查。
> 7. 不确定的分压比、欠压阈值、轮径、轮距、编码器参数、舵机脉宽和机械限位必须保留 `TODO`，不得自行猜测。
> 8. 不要删除低电压、通信看门狗、堵转、故障停车等安全逻辑。
> 9. 将检查和实车测试步骤更新到 `docs/test_record.md`。
>
> 修改前先给出计划。完成后提供：修改摘要、涉及文件、构建或静态检查结果、实车测试步骤、未验证内容和风险、异常时的安全停止方法。

## 第一阶段禁止事项

- 不同时重写 STM32、RDK 视觉和完整任务规划。
- 不直接用根目录旧 `main.c` 覆盖 CubeMX 的正式 `main.c`。
- 不在中断或串口回调中调用 `HAL_Delay()`、阻塞式串口或耗时日志。
- 不在未确认参数时直接采用历史固定值作为比赛参数。
- 不进行无人看护的落地电机测试。
