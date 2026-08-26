# 智能救援机器人

本仓库用于2026上海工创大赛暨2027国赛“智能救援赛项”。机器人采用RDK X5与STM32F405双控制器架构，自主完成目标搜索、识别、接近、围捕拖拽、转运和安全停车。

## 当前状态

仓库仍处于分阶段联调阶段，不是可直接参赛的完整固件。

已经完成或有实测记录：

- PB3/PB4/PB5三按钮配置与安全启动门控骨架。
- STM32上电默认停车和错误路径强制停车。
- 旧双轮阶段的 M3/M4 架空方向、编码器和 PID 单模块测试（仅作历史验证依据）。
- 新四驱机械基线：左前 M3、右前 M4、左后 M1、右后 M2，4 台额定7.4 V/400 RPM、实际使用12 V的宽电压MG310，13 PPR/3.3～5 V霍尔磁编码器和48 mm车轮。
- RDK X5与STM32 UART4双向PING/PONG诊断链路。
- Windows经RDK和ST-Link远程烧录STM32。
- UART4正式V1协议的文档定义。
- RDK X5物资YOLOv5识别、StereoNet最近目标深度与人工中心范围对准网页工具。

尚未完成：

- UART4正式V1协议的RDK/STM32双端实现。
- M1～M4 四电机驱动、四路编码器闭环、同侧轮同步和四驱堵转/打滑保护。
- M1～M4 四轮速度闭环、同侧同步、通信看门狗、低电压、堵转和IWDG完整联调。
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

## 目录

| 路径 | 用途 |
| --- | --- |
| `stm32_firmware/` | 唯一正式STM32工程 |
| `rdk_vision/` | RDK视觉工程；当前包含物资识别、最近目标深度与中心范围对准 |
| `tests/` | 跨控制器和主机侧测试 |
| `docs/` | 设计、协议、测试记录和器件资料 |
| `saved_versions/` | 历史测试快照，只作参考 |
| 根目录旧`main.c`、`app_config.h` | 历史草稿，不属于正式Keil工程 |

## 本机检查

在Windows PowerShell中运行：

```powershell
powershell -ExecutionPolicy Bypass -File stm32_firmware/tests/run_host_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/rdk_stm32_uart4_link/run_host_checks.ps1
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
