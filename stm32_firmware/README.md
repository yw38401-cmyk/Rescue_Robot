# STM32F405正式固件工程

本目录是项目唯一正式STM32工程，使用STM32 HAL并保留CubeMX生成结构。

## 当前实现

- PB3/PB4/PB5低有效按钮和非阻塞消抖。
- 红蓝互斥、RDK同阵营确认和单次启动门控骨架。
- 上电、初始化失败和错误处理时 M1～M4 的PWM比较值及方向输出全部归零；M1使用PA0/TIM5_CH1、M2使用PA5/TIM2_CH1。
- 原TIM5舵机软件PWM时基已迁移到TIM6（10 μs）；舵机模块尚未接入，实际周期、抖动、CPU占用和UART影响仍须后续验证。
- PA10蜂鸣器上电诊断任务。
- 板载LSM6DS3TR-C诊断模块：PB2高电平、PB6/PB7 I2C1、身份与六轴原始数据检查，并通过UART4异步输出遥测。
- 已迁入实车验证过的四轮速度PI、板载IMU角速度中环、相对航向角外环及单侧驱动小半径转向；M1/M3软件正交编码器分别为PB14/PB15和PC8/PC9。
- 主机侧覆盖启动门控、默认停车、运动许可撤销、IMU故障停车、堵转停车、双向单侧驱动和板载IMU HAL替身测试。

当前正式应用仍持续撤销底盘运动许可，不是比赛固件。四驱位置固定为M3左前、M4右前、M1左后、M2右后。根目录 `docs/protocol.md` 定义的正式16字节V1协议、通信看门狗、低电压、IWDG、舵机和完整状态机尚未接入。

特别说明：此前57.5～61.5 cm和134.8 cm均为定时运行后的测量结果，不是定距离停车。轮径、每圈整数计数和负载换算未冻结前，正式工程不提供“前进X mm”接口，也不得把经验值0.1474 mm/计数当作有效标定。

## 下一阶段

1. 独立验证定距离加速、巡航、减速和停车，并冻结四轮每圈计数与负载滚动周长。
2. 完成闭环倒车、平滑启停和前进/后退/转向安全切换。
3. 实现`docs/protocol.md`规定的UART4 V1协议、启动握手、通信看门狗和运动指令看门狗。
4. 标定ADC电池电压并接入低压保护，然后启用IWDG。
5. 确认PC0/PC1舵机映射并完成方框与云台的独立安全标定。

整车当前完成度、视觉和机械缺口统一记录在`../docs/current_development_status.md`。

## 工程入口

| 文件 | 用途 |
| --- | --- |
| `stm32_firmware.ioc` | CubeMX配置基线 |
| `MDK-ARM/stm32_firmware.uvprojx` | Keil工程 |
| `Core/Src/main.c` | CubeMX主程序及USER CODE接入点 |
| `Core/Src/robot_app.c` | 正式应用调度与安全停车骨架 |
| `Core/Src/robot_start_gate.c` | 与HAL无关的阵营和启动门控 |
| `Core/Src/chassis_controller.c` | 已验证三环、四轮编码器、限幅与故障停车 |
| `tests/` | 电脑端单元与HAL替身测试 |

当前正式工程使用8 MHz HSE经PLL到168 MHz；该时钟已经完成板载IMU和多轮底盘测试。CubeMX重新生成或修改时钟后仍须重新执行上电、UART4、I2C和定时器回归。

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

- UART4看门狗和低压保护接入前，正式应用不得把底盘运动许可置为true。
- 中断和回调中禁止延时、阻塞串口和耗时日志。
- 调试器暂停时软件超时可能失效，电机动力必须有人工物理断开手段。
- 构建输出和个人Keil状态由 `.gitignore` 排除，不应提交。
