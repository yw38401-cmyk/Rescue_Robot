# M2 右后单电机 3 秒安全测试

本目录是与正式 `stm32_firmware/` 隔离的独立测试工程，只用于 M2 右后 MG310 电机架空检查，不是比赛固件，禁止落地或无人值守运行。

## 硬件映射

| 项目 | 参数/映射 |
| --- | --- |
| 电机 | MG310，额定 7.4 V / 400 RPM，宽电压 7～13 V，本次动力电压 12 V |
| 车轮 | 标称直径 48 mm |
| 电机位置 | M2 右后 |
| M2 PWM | PA5 / TIM2_CH1 |
| M2 IN1 / IN2 | PA3 / PA4 |
| M2 编码器插座 | JP501（编码器 2） |
| M2 编码器信号 | PC6 / PC7，TIM8_CH1+CH2 正交编码器模式 |
| 编码器参数 | 霍尔编码器，13 PPR，3.3～5 V |

以上电气映射来自控制板说明书，M2方向A测试中的连续计数已经确认JP501排线对应M2。控制板GPIO是3.3 V逻辑；不得把未知的5 V推挽A/B信号直接接入MCU。

按 13 PPR 和 20.409 减速比计算，理论约为 265.317 脉冲/输出轴圈；若 A/B 正交四倍频，理论约为 1061.268 计数/输出轴圈。该值只能用于检查数量级，正式闭环常数必须实测标定。

## 固件行为

1. 上电、复位和初始化期间 M1～M4 全部停车，PA0（M1 PWM）保持 GPIO 低电平。
2. 不会自动运行；PB3 稳定按下 30 ms 后才启动。
3. 只启动 M2 的 TIM2_CH1，PWM 限制为 `160/1049`，约 15.3%。
4. 方向A（PA3高、PA4低）实测为相对车头反向；方向B（PA3低、PA4高）已架空复测确认为前进，编码器前进符号为正。
5. 最多运行 3000 ms，随后 PWM 与全部方向脚清零并锁存 `COMPLETE`。
6. 运行中 400 ms 没有编码器变化则进入 `STALL_FAULT` 并停车。
7. 运行中再次按 PB3，或按下 PB4/PB5，立即进入 `ABORTED` 并停车。
8. UART4（PC10 TX、PC11 RX）以 115200 8N1、每 100 ms 非阻塞发送一行遥测。

遥测格式：

```text
M2,tick=1250,state=RUNNING,elapsed=720,pwm=160,enc=315,delta=190
```

`delta` 是本次按下 PB3 后的编码器增量。完成后应看到 `state=COMPLETE,elapsed=3000,pwm=0`。

## 构建与文件

Keil 工程：

```text
tests/motor_m2_single_3s/stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

主机测试：

```powershell
powershell -ExecutionPolicy Bypass -File tests/motor_m2_single_3s/tests/run_host_test.ps1
```

构建产物：

```text
tests/motor_m2_single_3s/stm32_firmware/MDK-ARM/stm32_firmware/motor_m2_single_3s.hex
```

2026-08-12 使用 Keil ARM Compiler 5.06 update 5 全量构建通过：0 Error、0 Warning。HEX SHA-256：

```text
5A7F38E510859F799391A19C9F1DEE0F496FB72D9C2C28EDB14D913C07D04339
```

RDK 终端程序：

```text
tests/motor_m2_single_3s/rdk/m2_uart_monitor.py
```

当前 RDK 地址为 `sunrise@10.60.190.204`。从 Windows PowerShell 传输 HEX 和监视脚本：

```powershell
scp -O ".\tests\motor_m2_single_3s\stm32_firmware\MDK-ARM\stm32_firmware\motor_m2_single_3s.hex" ".\tests\motor_m2_single_3s\rdk\m2_uart_monitor.py" sunrise@10.60.190.204:/home/sunrise/
```

## 实车步骤

1. 断开电机动力，只保留 STM32 逻辑电源或 ST-Link。
2. 确认 M2 是右后电机，M2 编码器排线接 JP501；不要拆分或带电插拔排线。
3. 全部车轮可靠架空并固定车体，人员守在物理总断电开关旁。
4. 烧录本目录新生成的 HEX；先不接动力，确认 PA5、PA3、PA4 以及其余电机方向脚均无异常输出。
5. 用具有限流功能的 12 V 电源接通动力，确认未按 PB3 时所有电机静止。
6. 启动 RDK 终端监视，短按一次 PB3；观察是否只有 M2 右后轮运行。
7. 记录相对车头的旋向、3 秒 `delta`、是否自动停车、电流、异响、振动和温升。
8. 复测方向B时应相对车头前进；若现象与已冻结基线不一致，不要立即重复运行，先物理断电并检查接线和烧录文件。

## 异常停止

出现方向异常、其他电机动作、轮子不转、剧烈振动、过流、接头发热、冒烟或快速温升时，立即物理切断电机动力电源或整车总电源。PB3/PB4/PB5、复位、调试器暂停和终端退出都不能作为唯一急停手段。
