# STM32F405正式固件工程

本目录是项目唯一正式STM32工程，使用STM32 HAL并保留CubeMX生成结构。

目标架构已经冻结为“一个STM32基础动作执行器 + 一个RDK控制链路网关 + 多个RDK模式”。正式物理链路为USBC500 USB CDC，UART4仅作回退。正式STM32只保存轮径/counts、前馈/PI、转向和安全阈值，不保存遥控、自主等上层模式；模式切换由`../rdk_control/`完成。正式V1底盘执行器和安全链已经接入，舵机与完整比赛状态机仍未完成。

## 当前实现

- PB3/PB4/PB5低有效按钮和非阻塞消抖；自主模式继续用于启动/红方/蓝方，已认证的remote/gamepad停车状态下则用于PC0方框舵机135°回中、±5°步进和双键关闭。
- 红蓝互斥、TEAM_CONFIRM和START_ACK完整启动门控。
- 上电、初始化失败和错误处理时 M1～M4 的PWM比较值及方向输出全部归零；M1使用PA0/TIM5_CH1、M2使用PA5/TIM2_CH1。
- 原TIM5舵机软件PWM时基已迁移到TIM6（10 μs）；正式舵机模块和方框实体按键入口已经接入，实际周期、抖动、CPU占用、机构安全端点和控制链路影响仍须实车验证。
- PA10蜂鸣器上电诊断任务。
- 板载LSM6DS3TR-C模块：PB2高电平、PB6/PB7 I2C1、身份与六轴原始数据检查；正式构建关闭ASCII日志，由V1独占USB CDC。
- 65 mm轮参数集中冻结在`Core/Inc/chassis_calibration_65mm.h`，不再由大量Keil工程宏分别覆盖。
- 正式控制器已接入四轮逐轮正反PWM域前馈、固定PI、低速混合测速、S形速度规划、正反定距离、直线航向补偿和四轮同向滚动转向。
- 单侧支点和低档不稳定原地转向仍禁止；新增独立`PIVOT_CMD`仅开放2026-09-01落地通过的80档（轮缘800 mm/s），90档为协议硬上限。左右轮反向前强制800 ms零PWM换向，堵转、IMU、低压和双看门狗保护不变。
- 主机侧覆盖启动门控、默认停车、运动许可撤销、65 mm距离换算、逐轮前馈、正反方向、滚动转向、IMU故障和堵转停车。
- V1固定16字节接收/发送、CRC重同步、400/200 ms双看门狗、急停、连续速度、原地差速和正向距离命令。
- 编码器临界区一致快照、IMU样本60 ms新鲜度门控和约2 s独立看门狗。
- PC3电池ADC采样：已用整车主电源入口10.85～12.60 V实物标定，原始值低于1190（3S 10.50 V，单节3.50 V）连续500 ms锁止，高于1800视为采样故障；换算电压使用实测等效10.950:1倍率作静态诊断。

当前`BATTERY_MONITOR_CALIBRATED=1`表示已完成2026-08-27可调电源静态标定；低压保护直接比较ADC原始值。当次电源面板值未经外部万用表复核，且尚未完成带载压降验收；详见`../docs/battery_adc_calibration_20260827.md`。四驱位置固定为M3左前、M4右前、M1左后、M2右后。舵机和完整比赛状态机尚未接入。

当前65 mm轮距离比例冻结为`9956 counts/2 m`，正式控制器已经提供正反定距离接口。该比例是当前载荷和地面的有效值，不等于理论轮周，也不能提供绝对横向位置。

## 下一阶段

1. 烧录标定版后在可调电源上验证`raw<1190`连续500 ms锁止，恢复12.00 V后仍不自动解除，必须复位。
2. 完成电脑WASD架空方向、换向死区和双看门狗故障注入，再做低速落地回归。
3. 确认PC0/PC1舵机零点、软限位和动作速率。
4. 明天新增手柄输入模式；只映射语义命令，不分叉STM32参数或固件。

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
| `Core/Inc/chassis_calibration_65mm.h` | 65 mm轮正式冻结参数唯一代码入口 |
| `tests/` | 电脑端单元与HAL替身测试 |

现场完整操作见`../docs/formal_firmware_operation_manual.md`，参数解释见
`../docs/chassis_65mm_frozen_parameters.md`。

当前正式工程使用8 MHz HSE经PLL到168 MHz；该时钟已经完成板载IMU和多轮底盘测试。CubeMX重新生成或修改时钟后仍须重新执行上电、USB CDC、UART4回退、I2C和定时器回归。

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

- 控制链路看门狗和低压保护接入前，正式应用不得把底盘运动许可置为true。
- 中断和回调中禁止延时、阻塞串口和耗时日志。
- 调试器暂停时软件超时可能失效，电机动力必须有人工物理断开手段。
- 构建输出和个人Keil状态由 `.gitignore` 排除，不应提交。
