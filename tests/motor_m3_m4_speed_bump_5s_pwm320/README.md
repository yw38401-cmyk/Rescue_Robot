# M3/M4 减速带 5 秒测试（PWM 320）

本目录是独立的低速落地诊断工程，用于在 M3/M4 短测和空载测试通过后，尝试越过低矮减速带。它不是正式比赛固件，不能用于无人值守或连续行驶。

## 动作与保护

1. STM32 上电或复位后，所有电机输出先保持为零。
2. 初始化成功后保持停车至少 3 秒，不会自动启动。
3. 3 秒后短按 PB3，M3/M4 以 `320/1049`（约 30.5%）PWM 向候选前进方向运行。
4. 最多运行 5 秒后自动停车，并锁存在完成状态；不会循环，也不会再次启动。
5. 任一路编码器连续 500 ms 没有变化，提前进入 `STALL_FAULT` 并停车。
6. 运行中再次短按 PB3，或任意时刻按 PB4/PB5，都会立即锁止停车。

代码没有使用 `HAL_Delay()`，运行时间、延时和停转保护均由 `HAL_GetTick()` 非阻塞判断。

## 接口映射

| 功能 | STM32 引脚 | 定时器/输出 |
| --- | --- | --- |
| M3 PWM | PA6 | TIM3_CH1 |
| M3 IN1/IN2 | PA7 / PC4 | GPIO |
| M4 PWM | PB1 | TIM3_CH4 |
| M4 IN1/IN2 | PC5 / PB0 | GPIO |
| 左轮编码器 | PC8 / PC9 | 双边沿 EXTI 软件正交解码 |
| 右轮编码器 | PA8 / PA9 | TIM1 编码器模式 |

候选方向为 M3 方向 B、M4 方向 A。该组合由此前确认的倒车组合同时反转得到，但换回接口后仍须重新架空观察，不能直接落地。

## 编译与产物

Keil 工程：

```text
stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

主机测试：

```powershell
powershell -ExecutionPolicy Bypass -File tests/motor_m3_m4_speed_bump_5s_pwm320/tests/run_host_test.ps1
```

已生成 HEX：

```text
stm32_firmware/MDK-ARM/stm32_firmware/motor_m3_m4_speed_bump_5s_pwm320.hex
SHA256: A99A63A94AEFC4EA131C7971BF38FD3D9F2D0C1F9B65D71A9B038C2A77664C16
```

## 电脑直连 ST-Link 烧录

先断开电机动力电源，打开：

```text
stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

在 Keil 中确认 `Debug` 为 `ST-Link Debugger`，`Utilities` 使用同一目标驱动，并且 Flash Algorithm 包含 `STM32F4xx 1MB Flash`（`0x08000000`，大小 `0x00100000`）。重新 Build 后点击 Download。

下载成功后通常会自动复位，但程序不会自行启动。烧录时仍应保持动力电源断开；准备完成后再接通动力电源，等待至少 3 秒并短按 PB3。

## RDK 远程烧录（可选）

烧录前断开电机动力电源。Windows PowerShell 上传：

```powershell
scp -O ".\tests\motor_m3_m4_speed_bump_5s_pwm320\stm32_firmware\MDK-ARM\stm32_firmware\motor_m3_m4_speed_bump_5s_pwm320.hex" sunrise@192.168.1.204:/home/sunrise/
```

RDK 上烧录：

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/motor_m3_m4_speed_bump_5s_pwm320.hex verify reset exit"
```

OpenOCD 执行 `reset` 后仍保持停车，必须等待至少 3 秒并短按 PB3 才启动。

## 减速带测试步骤

1. 必须先完成 M3/M4 架空 1 秒方向测试；方向不正确时禁止落地。
2. 固定 3S 800 mAh 电池、RDK、相机和上层结构，降低并锁紧可移动重物；确认减速带高度、坡度和底盘离地间隙不会发生硬碰撞，具体允许尺寸仍是 `TODO`。
3. 让车头与减速带垂直，减速带前后留出足够缓冲区域，禁止人员站在车辆正前方或正后方。
4. 断开动力电源后烧录；接通动力后确认机器人保持停车。
5. 一名操作员守在物理断电开关旁，另一名观察车体俯仰和车轮状态；等待 3 秒后短按 PB3。
6. 车辆最多运行 5 秒。越过后若未自动停车，立即按 PB3/PB4/PB5并准备物理断电。
7. 记录是否成功越过、所需时间、M3/M4编码器增量、电池前后电压，以及电机和 U301/TB6612 温升。
8. 如果无法越过或轮子停转，不要持续顶住减速带，也不要连续重复复位；先断电检查机械干涉、电流和驱动温度。

## 风险与停止方法

- 这是开环 PWM 测试，没有左右轮速度闭环，可能跑偏；不得无人值守。
- 越障时必须考虑重心变化：RDK 位于顶板，前轮抬升会使整车俯仰并改变轮胎载荷；电池等较重部件应固定在尽可能低的位置。
- 500 ms 保护依赖编码器接线正确，不能替代物理断电。
- 当前没有低电压、通信看门狗和闭环速度控制，不得作为比赛固件。
- 出现反向、剧烈振动、异响、堵转、过流、冒烟或快速升温时，立即切断电机动力电源或总电源。按键、复位、SSH 和调试器暂停都不能作为唯一急停手段。
