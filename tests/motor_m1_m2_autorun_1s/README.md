# M1/M2 上电自动运行 1 秒测试

本目录是独立的架空诊断工程，用于确认控制板 U300（M1/M2）驱动输出。它不是正式比赛固件，也不能用于落地行驶。

## 自动动作

1. STM32 上电或复位后，所有电机输出先保持为零。
2. 初始化成功后继续停车等待 3 秒，给操作人员留出断电时间。
3. 第 3 秒到达后，M1/M2 自动以 `160/1049`（约 15%）PWM 运行。
4. 最多运行 1 秒后自动停车，并锁存在完成状态；不会循环，也不会再次自动运行。
5. 任一路编码器连续 500 ms 没有变化，提前进入 `STALL_FAULT` 并停车。
6. PB3、PB4、PB5 任意一个检测到低电平都会立即锁止停车。

代码没有使用 `HAL_Delay()`，运行时间、延时和停转保护均由 `HAL_GetTick()` 非阻塞判断。

## 接口映射

| 功能 | STM32 引脚 | 定时器/输出 |
| --- | --- | --- |
| M1 PWM | PA0 | TIM2_CH1 |
| M1 IN1/IN2 | PA1 / PA2 | GPIO |
| M2 PWM | PA5 | TIM2_CH1（与 M1 同步） |
| M2 IN1/IN2 | PA3 / PA4 | GPIO |
| 左轮编码器 | PC8 / PC9 | 双边沿 EXTI 软件正交解码 |
| 右轮编码器 | PA8 / PA9 | TIM1 编码器模式 |

候选方向为 M1 方向 B、M2 方向 A。M1/M2 接口和车轮线序尚未实车确认，因此本次只允许架空观察，不能假定它一定是整车前进方向。

## 编译与产物

Keil 工程：

```text
stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

主机测试：

```powershell
powershell -ExecutionPolicy Bypass -File tests/motor_m1_m2_autorun_1s/tests/run_host_test.ps1
```

已生成 HEX：

```text
stm32_firmware/MDK-ARM/stm32_firmware/motor_m1_m2_autorun_1s.hex
SHA256: A8B21CA4D6A980A722790649257BED974B03B2FB3D9C31C4B4FB6610C65E26CB
```

## 烧录

烧录前断开电机动力电源。Windows PowerShell 上传：

```powershell
scp -O ".\tests\motor_m1_m2_autorun_1s\stm32_firmware\MDK-ARM\stm32_firmware\motor_m1_m2_autorun_1s.hex" sunrise@192.168.1.204:/home/sunrise/
```

RDK 上烧录：

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/motor_m1_m2_autorun_1s.hex verify reset exit"
```

OpenOCD 执行 `reset` 后，3 秒倒计时会立刻开始。烧录时必须保持电机动力电源断开。

## 实车架空步骤

1. 将两只驱动轮可靠架空，并确保车辆不会因振动跌落。
2. 确认电机动力线接到 M1/M2，编码器仍接当前 ENC3/ENC4 接口。
3. 断开动力电源后烧录，确认出现 `Verified OK` 和 `Resetting Target`。
4. 等自动测试结束并确认 PWM 已归零；再断电重启测试时，人员必须守在物理电源开关旁。
5. 接通动力电源并复位 STM32：前 3 秒应不动，随后两轮最多转动 1 秒。
6. 记录两轮是否转动、方向、停止时间和是否有异响；不要落地测试。

## 风险与停止方法

- 自动测试固件复位后会自行运行，不得无人值守，也不得在车轮落地时上电。
- 500 ms 保护依赖编码器接线正确，不能替代物理断电。
- 当前没有低电压、通信看门狗和闭环速度控制，不得作为比赛固件。
- 出现反向、剧烈振动、异响、堵转、过流、冒烟或快速升温时，立即切断电机动力电源或总电源。按键、复位、SSH 和调试器暂停都不能作为唯一急停手段。
