# STM32 2S 双电机全 PWM 前进调试版本

> 日期：2026-08-05
>
> 状态：有人值守的独立台架固件，不是比赛固件，不修改正式 `stm32_firmware/`。

## 用途与电池边界

本版用于手头临时 2S 电池时，检查两个 12 V 驱动电机在开环 100% PWM 下的方向、编码器计数、电流和温升，为后续 PID 标定准备数据。

- “全速”在本固件中仅表示 TIM3 比较值为 `1049/1049`，即 100% PWM。
- 电机实际电压及转速由 2S 电池的实际电压、内阻、接线和 TB6612 压降决定，不等于 12 V 额定转速。
- 当前临时电池已确认为 2S Li-Po、4000 mAh、8C，2026-08-05 测得静置电压 7.75 V。
- 8C 按铭牌容量换算为 32 A 理论持续放电能力，不代表 TB6612、接头、线束或电机可以承受 32 A。控制板手册给出 TB6612 单路持续约 1.2 A、峰值约 3.2 A，必须以实测电流和温升为准。
- 电池允许最低电压、保护板、接口和实际放电能力尚未确认，固件不猜测欠压阈值。

## 默认流程

1. 上电、复位和任何错误状态下，TIM3 CH1/CH4 为 0，M3/M4 四个方向引脚为低。
2. 第一次短按 PB3：两轮以 `160/1049`（约 15%）运行 1 秒。
3. 程序检查 M3 编码器增量为正、M4 为负；不一致则锁止，不允许进入全 PWM。
4. 第二次短按 PB3：两轮以 `1049/1049`（100% PWM）运行 5000 ms。
5. 5 秒到时自动清零 PWM 和方向输出，每次上电只允许完整运行一次。
6. 运行中再按 PB3，或 PB4/PB5 任意一路原始电平为低，立即停车并锁止。
7. 任一编码器连续 500 ms 没有变化，进入 `STALL_FAULT` 并锁止停车。

候选前进方向为 M3 方向 B、M4 方向 A：

```c
#define MOTOR_FORWARD_20S_M3_DIRECTION  -1
#define MOTOR_FORWARD_20S_M4_DIRECTION   1
```

2026-08-04 已实测相反组合 `M3 A + M4 B` 相对实际车头为倒车。当前组合是同时反转两侧得到的候选前进方向，仍必须先架空执行第一阶段并人工确认。

## Keil 工程与 HEX

打开：

```text
saved_versions/motor_2s_full_speed_forward_20260805/stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

预期输出：

```text
saved_versions/motor_2s_full_speed_forward_20260805/stm32_firmware/MDK-ARM/stm32_firmware/motor_2s_full_speed_forward.hex
```

工程使用 16 MHz HSI，不初始化 RTC/LSE，并通过相对路径复用正式工程 `stm32_firmware/Drivers`，没有重复保存 HAL/CMSIS。不要直接用 CubeMX 重新生成这个测试工程。

## 主机测试

```powershell
powershell -ExecutionPolicy Bypass -File saved_versions/motor_2s_full_speed_forward_20260805/tests/run_host_test.ps1
```

测试覆盖默认停车、1 秒低 PWM 检查、编码器方向判定、5 秒全 PWM、500 ms 停转保护和 PB4 立即锁止。

## RDK UART4遥测

2026-08-06已对本临时版本的全部自定义代码做可读性整理：M3正交编码器不再使用16项查表，而是明确列出正向、反向的每一种合法状态变化；电机方向和PWM拆成两个参数；按键消抖、停转判断、方向判断和遥测周期均展开为逐步`if/else`。RDK脚本也拆分为解析、名称查询、格式化和日志打开函数。CubeMX生成的外设初始化文件保持原样。

上电后固件先在电机停车状态采集32次PC3/ADC1原始值，把其平均值对应到本次用户实测的7.75 V。校准完成前固件不处理PB3，因此不会启动电机。

估算公式是：

```text
当前电压 = 当前ADC原始值 × 7750 mV ÷ 上电静置ADC平均值
```

这是临时单点估算，不是已标定的比赛电压采样。每次充电、放电或更换电池后，若静置电压不再是7.75 V，必须修改`motor_2s_telemetry.h`中的`MOTOR_2S_TELEMETRY_REFERENCE_MV`并重新构建，否则显示值会按比例偏差。

遥测代码按野火教学例程的直接风格整理为`Read_Battery()`和`Send_Report()`两个主要函数。它在主循环中通过UART4/115200/8N1每100 ms（运行中）或500 ms（停车时）输出一行，不再依赖UART发送完成中断；单次发送超时限制为20 ms。ADC尚未完成32次校准时也会先输出`battery_mv=0`，方便判断程序是否运行。

```text
TEL state=3 elapsed_ms=1200 battery_mv=... min_mv=... m3_total=... m4_total=... m3_run=... m4_run=... abort=... buzzer=... key_start=... key_red=... key_blue=...
```

PB3蜂鸣确认由独立的`pb3_buzzer.c`完成，只读取PB3并控制PA10，与ADC、电压和电机状态无关。PB3经过30 ms消抖后，每识别到一次新的按下沿，PA10都会高电平响300 ms；使用`HAL_GetTick()`到时关闭，不阻塞主循环。ADC条件仍只负责限制电机启动。`buzzer=1`表示蜂鸣器当前正在响，开关变化会立即上报，不必等待常规500 ms停车遥测周期。

`abort`会锁存首次中止原因：`1`=PB3再次按下、`2`=PB4低电平、`3`=PB5低电平、`4`=PB4/PB5同时低电平、`5`=程序外部停止。查看脚本会将其显示为可读名称；`keys=S/R/B`显示当前三个按键是否为低电平，`1`代表当前被判定为按下。

将查看脚本上传到RDK：

```powershell
scp -O ".\saved_versions\motor_2s_full_speed_forward_20260805\rdk\read_motor_telemetry.py" sunrise@192.168.1.204:/home/sunrise/
```

在RDK上运行：

```bash
python3 -m pip install --user pyserial
python3 /home/sunrise/read_motor_telemetry.py \
  --port /dev/ttyS1 \
  --output /home/sunrise/motor_2s_telemetry.log
```

不得同时运行旧的PING/PONG脚本或其他占用`/dev/ttyS1`的程序。先看到`WAITING_CHECK`且电压接近7.750 V，再按第一次PB3。

## 远程上传和烧录

Windows PowerShell：

```powershell
scp -O ".\saved_versions\motor_2s_full_speed_forward_20260805\stm32_firmware\MDK-ARM\stm32_firmware\motor_2s_full_speed_forward.hex" sunrise@192.168.1.204:/home/sunrise/
```

RDK：

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/motor_2s_full_speed_forward.hex verify reset exit"
```

## 实车台架顺序

1. 断开电机动力电源和舵机 BEC，先烧录并复位。
2. 可靠架空两只驱动轮，确认两路 PWM 为 0、四个方向输出为低。
3. 检查 2S 电池无鼓包、破损或接口松动；使用保险或可限流的电源方案，人员留在物理断电点旁。
4. 第一次按 PB3，只完成 1 秒架空方向检查。M3 左轮应从外侧观察逆时针，M4 右轮应顺时针，并再确认两轮相对实际车头是前进。
5. 若方向错误，立即断开动力电源，不要按第二次 PB3。
6. 仍保持车轮架空，第二次按 PB3 执行 5 秒100% PWM。记录空载电池电压、运行电压、峰值/稳态电流、编码器增量和温升。
7. 另行复位后，在运行阶段按 PB4 或 PB5，验证能立即锁止停车。
8. 架空全 PWM、方向、电流和温升未通过前，禁止落地测试。

## 可观察变量

- `g_motor_forward_20s_state`
- `g_motor_forward_20s_elapsed_ms`
- `g_motor_forward_20s_m3_encoder_total`
- `g_motor_forward_20s_m4_encoder_total`
- `g_motor_forward_20s_last_m3_delta`
- `g_motor_forward_20s_last_m4_delta`
- `g_motor_forward_20s_m3_invalid_transitions`
- `g_motor_forward_20s_abort_reason`
- `g_motor_2s_voltage_ready`
- `g_motor_2s_adc_raw`
- `g_motor_2s_adc_reference_raw`
- `g_motor_2s_battery_mv`
- `g_motor_2s_min_battery_mv`
- `g_motor_2s_adc_error_count`
- `g_motor_2s_uart_error_count`

电机运行时禁止暂停 CPU、单步或设置会命中的断点，否则计时和停转保护也会停止。

## 未验证风险

- 当前候选前进组合仍没有完成新固件的架空确认。
- 2S Li-Po 已知为 4000 mAh、8C、当前 7.75 V，但保护板、接口、单节一致性和允许最低电压未冻结；固件没有低电压保护。
- ADC电压只基于本次7.75 V静置电压的单点比例估算，不会根据显示值触发欠压停车，也不能代替最终分压比和ADC标定。
- 固定开环 100% PWM 不会纠正左右电机差异，不保证直线。
- 500 ms 编码器保护无法识别车转打滑，也不是电流型堵转保护。
- 本固件没有正式通信看门狗、IWDG、低电压、碰撞保护或闭环 PID。

## 异常时停止

出现方向错误、剧烈振动、异响、过流、电池或接头发热、鼓包、冒烟或驱动芯片/电机快速升温时，立即物理断开电机动力电源或整车总电源。PB3/PB4/PB5、复位键、SSH 命令和调试器暂停都不能作为唯一急停手段。
