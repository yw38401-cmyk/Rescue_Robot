# 智能救援机器人

本仓库用于2026上海工创大赛暨2027国赛“智能救援赛项”。机器人采用RDK X5与STM32F405双控制器架构，自主完成目标搜索、识别、接近、围捕拖拽、转运和安全停车。

## 当前状态

仓库仍处于分阶段联调阶段，不是可直接参赛的完整固件。

已经完成或有实测记录：

- PB3/PB4/PB5三按钮配置与安全启动门控骨架。
- STM32上电默认停车和错误路径强制停车。
- 旧双轮阶段的 M3/M4 架空方向、编码器和 PID 单模块测试（仅作历史验证依据）。
- 新四驱机械基线：左前 M3、右前 M4、左后 M1、右后 M2，4 台额定7.4 V/400 RPM、实际使用12 V的宽电压MG310，13 PPR/3.3～5 V霍尔磁编码器和已安装的65 mm天然橡胶轮。此前48 mm轮的运动标定已冻结为历史基线，当前按[65 mm轮胎重标定计划](docs/wheel_65mm_recalibration.md)重新验收。
- RDK X5与STM32 UART4双向PING/PONG诊断链路。
- Windows经RDK和ST-Link远程烧录STM32。
- UART4正式V1协议的文档定义。
- RDK X5物资YOLOv5识别、StereoNet最近目标深度与人工中心范围对准网页工具。
- Windows经RDK的Mode72底盘遥控、双舵机台架UI和V1主动链路已有独立测试实现。
- RDK统一控制网关、单控制租约及`remote/autonomous`模式脚本框架已建立；网关是后续唯一UART4所有者。

尚未完成：

- 把独立Mode45～76已验证的底盘执行器全部合并进正式STM32统一执行固件。
- 统一协议仍缺正式转角动作、动作完成事件和有界在线参数提交接口。
- 低电压、IWDG以及统一网关切换后的完整实车故障注入和耐久验收。
- 两路舵机的机构映射、方向、软限位、电流和温升标定。
- RDK视觉到STM32的正式协议输出、避障和完整任务规划。
- 正式HSE/PLL时钟恢复与整车比赛流程验证。

## 阅读顺序

1. [AGENTS.md](AGENTS.md)：协作、安全和完成标准。
2. [docs/README.md](docs/README.md)：当前设计、协议、测试和历史交接索引。
3. [docs/overall_vehicle_design.md](docs/overall_vehicle_design.md)：整车设计基线。
4. [docs/protocol.md](docs/protocol.md)：RDK与STM32唯一正式UART4协议。
5. [docs/test_record.md](docs/test_record.md)：构建、台架和实车记录。
6. [stm32_firmware/README.md](stm32_firmware/README.md)：正式STM32工程入口。
7. [rdk_control/README.md](rdk_control/README.md)：RDK统一UART网关和模式切换入口。

## 目录

| 路径 | 用途 |
| --- | --- |
| `stm32_firmware/` | 唯一正式STM32工程 |
| `rdk_vision/` | RDK视觉工程；当前包含物资识别、最近目标深度与中心范围对准 |
| `rdk_control/` | RDK统一UART4网关、遥控/自主模式和切换服务 |
| `pc_remote_control/` | Windows UI与旧桥回退资料；新部署由`rdk_control`接管UART |
| `tests/` | 跨控制器和主机侧测试 |
| `docs/` | 设计、协议、测试记录和器件资料 |
| `saved_versions/` | 历史测试快照，只作参考 |
| 根目录旧`main.c`、`app_config.h` | 已从当前树删除；只在Git历史/本机归档中追溯 |

## 本机检查

在Windows PowerShell中运行：

```powershell
powershell -ExecutionPolicy Bypass -File stm32_firmware/tests/run_host_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/rdk_stm32_uart4_link/run_host_checks.ps1
powershell -ExecutionPolicy Bypass -File rdk_control/run_host_tests.ps1
```

正式Keil工程：

```text
stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

Keil对象文件、链接产物、HEX、构建日志和个人IDE状态不会纳入版本控制。

## 安全

- 电机首次测试必须架空车轮并有人值守。
- 舵机首次测试必须脱开连杆，使用匹配实物的独立BEC并与STM32共地。
- 舵机禁止直接连接满电3S电池。
- 通信、复位、调试器暂停或程序故障时，电机必须默认停车。
- 出现失控、异响、冒烟、过流或异常温升时，立即物理切断电机动力电源、舵机BEC或整车总电源。
