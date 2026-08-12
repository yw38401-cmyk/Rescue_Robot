# STM32F405正式固件工程

本目录是项目唯一正式STM32工程，使用STM32 HAL并保留CubeMX生成结构。

## 当前实现

- PB3/PB4/PB5低有效按钮和非阻塞消抖。
- 红蓝互斥、RDK同阵营确认和单次启动门控骨架。
- 上电、初始化失败和错误处理时 M1～M4 的PWM比较值及方向输出全部归零；M1使用PA0/TIM5_CH1、M2使用PA5/TIM2_CH1，但正式运动状态机完成前不启动PWM，仍不开放运动。
- 原TIM5舵机软件PWM时基已迁移到TIM6（10 μs）；舵机模块尚未接入，实际周期、抖动、CPU占用和UART影响仍须后续验证。
- PA10蜂鸣器上电诊断任务。
- UART4固定12字节PING/PONG诊断模块。
- 主机侧启动门控和HAL替身测试。

当前仍持续强制底盘停车，不是比赛固件。四驱位置固定为M3左前、M4右前、M1左后、M2右后。根目录 `docs/protocol.md` 定义的正式16字节V1协议尚未接入；M1/M2独立PWM方案、四路编码器闭环、低电压、堵转、IWDG、舵机和完整状态机也尚未完成。

## 工程入口

| 文件 | 用途 |
| --- | --- |
| `stm32_firmware.ioc` | CubeMX配置基线 |
| `MDK-ARM/stm32_firmware.uvprojx` | Keil工程 |
| `Core/Src/main.c` | CubeMX主程序及USER CODE接入点 |
| `Core/Src/robot_app.c` | 正式应用调度与安全停车骨架 |
| `Core/Src/robot_start_gate.c` | 与HAL无关的阵营和启动门控 |
| `tests/` | 电脑端单元与HAL替身测试 |

当前诊断构建临时使用16 MHz HSI并关闭RTC/LSE。正式HSE/PLL恢复前必须单独完成硬件和时钟验证。

## 构建与测试

Keil ARM Compiler 5工程：

```text
MDK-ARM/stm32_firmware.uvprojx
```

电脑端测试：

```powershell
powershell -ExecutionPolicy Bypass -File tests/run_host_tests.ps1
```

CubeMX重新生成代码前先确认所有用户接入位于 `USER CODE` 区或独立模块，并在生成后重新检查Keil工程文件列表、引脚、时钟、中断优先级和上电输出。

## 安全

- UART诊断、按钮测试和蜂鸣器测试不得开放非零电机PWM。
- 中断和回调中禁止延时、阻塞串口和耗时日志。
- 调试器暂停时软件超时可能失效，电机动力必须有人工物理断开手段。
- 构建输出和个人Keil状态由 `.gitignore` 排除，不应提交。
