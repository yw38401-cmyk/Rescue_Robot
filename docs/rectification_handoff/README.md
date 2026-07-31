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
└── 03_new_dialog/
    └── new_dialog_prompt.md
```

## 阅读顺序

1. `01_conversation/conversation_summary.md`
   - 了解机械、电池、舵机、按钮、CubeMX 和 GitHub 操作的完整讨论背景。
2. `02_audit/repository_audit_rectification_handoff.md`
   - 查看 P0/P1/P2 问题、整改顺序、验收标准和安全要求。
3. `03_new_dialog/new_dialog_prompt.md`
   - 复制其中的任务文本，在新的 Codex 对话中开始第一阶段整改。

## 其他相关文件

- `../../overall_vehicle_design.md`：整车总体设计方案。
- `../../test_record.md`：当前静态检查与实车测试记录。
- `../../../AGENTS.md`：项目协作规则和完成标准。

## 当前最优先事项

正式 `stm32_firmware` 目前只有 CubeMX 外设初始化，机器人应用逻辑没有接入。新对话应先完成 STM32 正式工程边界和三按钮安全启动整改，不要同时展开 RDK 视觉开发。
