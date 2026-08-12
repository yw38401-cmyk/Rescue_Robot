# M3/M4 空载持续运行 60 秒测试

本目录是独立的架空耐久诊断工程，用于观察控制板 U301（M3/M4）、电机、接插件和电池在低 PWM 空载连续运行约 1 分钟时的表现。它不是正式比赛固件，也不能用于落地行驶。

## 自动动作

1. STM32 上电或复位后，所有电机输出先保持为零。
2. 初始化成功后继续停车等待 5 秒，给操作人员留出断电时间。
3. 第 5 秒到达后，M3/M4 自动以 `160/1049`（约 15%）PWM 运行。
4. 最多运行 60 秒后自动停车，并锁存在完成状态；不会循环，也不会再次自动运行。
5. 任一路编码器连续 500 ms 没有变化，提前进入 `STALL_FAULT` 并停车。
6. PB3、PB4、PB5 任意一个检测到低电平都会立即锁止停车。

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
powershell -ExecutionPolicy Bypass -File tests/motor_m3_m4_no_load_60s/tests/run_host_test.ps1
```

已生成 HEX：

```text
stm32_firmware/MDK-ARM/stm32_firmware/motor_m3_m4_no_load_60s.hex
SHA256: 06F8A555D1BE3F6DDFCD815CA49467E7625E3941A42C464723F6B41731C565E1
```

## 电脑直连 ST-Link 烧录

先断开电机动力电源，打开：

```text
stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

在 Keil 中确认 `Debug` 为 `ST-Link Debugger`，`Utilities` 使用同一目标驱动，并且 Flash Algorithm 包含 `STM32F4xx 1MB Flash`（`0x08000000`，大小 `0x00100000`）。重新 Build 后点击 Download。

下载成功后通常会自动复位，5 秒倒计时随即开始；动力电源必须保持断开。准备实测时再接通动力电源并按一次 STM32 复位键。

## RDK 远程烧录（可选）

烧录前断开电机动力电源。Windows PowerShell 上传：

```powershell
scp -O ".\tests\motor_m3_m4_no_load_60s\stm32_firmware\MDK-ARM\stm32_firmware\motor_m3_m4_no_load_60s.hex" sunrise@192.168.1.204:/home/sunrise/
```

RDK 上烧录：

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/motor_m3_m4_no_load_60s.hex verify reset exit"
```

OpenOCD 执行 `reset` 后，5 秒倒计时会立刻开始。烧录时必须保持电机动力电源断开。

## 当前测试电池

- 3S，800 mAh，标称 45C。
- 按标称值计算，`0.8 Ah × 45C = 36 A`，但这只是电池标签能力，不是允许 TB6612 或线路承受 36 A。
- 代码不根据电池 C 数提高 PWM，也没有实现电芯电压检测。
- 测试前后使用电压表或电芯检测器记录总电压和每节电芯电压；实际允许下限必须按电池厂家规格冻结，目前仍是 `TODO`。
- 电池鼓包、破损、明显升温、单节异常不一致或电压快速下跌时禁止继续测试。

## 实车架空步骤

1. 将两只驱动轮可靠架空，并确保车辆不会因振动跌落。
2. 确认电机动力线接回 M3/M4，编码器仍接当前 ENC3/ENC4 接口。
3. 断开动力电源后烧录，确认出现 `Verified OK` 和 `Resetting Target`。
4. 等自动测试结束并确认 PWM 已归零；再断电重启测试时，人员必须守在物理电源开关旁。
5. 接通动力电源并复位 STM32：前 5 秒应不动，随后两轮最多持续转动 60 秒。
6. 在 0、15、30、45、60 秒观察异响、振动、接头松动和转速是否明显下降；不要用手接触旋转件。
7. 停车并切断动力后，记录两轮编码器增量、电池测试前后电压，以及两台电机、U301/TB6612 和电池的温升。

## 风险与停止方法

- 自动测试固件复位后会自行运行 60 秒，不得无人值守，也不得在车轮落地时上电。
- 500 ms 保护依赖编码器接线正确，不能替代物理断电。
- 当前没有低电压、通信看门狗和闭环速度控制，不得作为比赛固件。
- 出现反向、剧烈振动、异响、堵转、过流、冒烟或快速升温时，立即切断电机动力电源或总电源。按键、复位、SSH 和调试器暂停都不能作为唯一急停手段。
