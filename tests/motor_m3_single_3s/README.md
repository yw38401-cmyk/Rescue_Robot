# M3 左前单电机 3 秒安全测试

本目录是与正式 `stm32_firmware/` 隔离的独立测试工程，只用于当前连接在
M3 的左前 MG310 电机首次架空检查。它不是比赛固件，禁止落地或无人值守运行。

## 硬件基线

| 项目 | 参数/映射 |
| --- | --- |
| 电机 | MG310，额定 7.4 V/400 RPM，宽电压 7～13 V，测试使用 12 V |
| 车轮 | 标称直径 48 mm |
| 编码器 | 霍尔磁编码器，13 PPR，3.3～5 V |
| 机械位置 | M3 左前 |
| M3 PWM | PA6 / TIM3_CH1 |
| M3 IN1/IN2 | PA7 / PC4 |
| M3 编码器 | PC8 / PC9，双边沿EXTI软件正交解码 |

按 13 PPR 和 20.409 减速比计算，理论约为 265.317 脉冲/输出轴圈；若
A/B 正交四倍频，理论约为 1061.268 计数/输出轴圈。测试时必须记录实测整数，
不得直接把理论小数作为闭环标定常量。

## 固件行为

1. 上电、复位和初始化期间 M1～M4 全部停车。
2. 不会自动运行；PB3 保持低电平 30 ms 后才启动。
3. 只启动 M3 的 TIM3_CH1，PWM 固定限制为 `160/1049`，约 15.3%。
4. 实测确认方向A（PA7高、PC4低）对应M3左前轮相对车头前进，编码器符号为负。
5. 最多运行 3000 ms，随后清零 PWM 和全部方向脚并永久锁存在完成状态。
6. 400 ms 没有 M3 编码器变化时进入 `STALL_FAULT` 并停车。
7. 运行中松开 PB3 后再次按 PB3会锁止停车；PB4/PB5原始低电平立即停车。
8. 所有计时使用 `HAL_GetTick()`；中断和回调中没有延时或阻塞输出。

## UART4终端遥测

STM32通过UART4（PC10 TX、PC11 RX）每100 ms发送一行ASCII数据，115200、8N1。
发送使用 `HAL_UART_Transmit_IT()`，不会在中断或主循环中阻塞等待。格式示例：

```text
M3,tick=1250,state=RUNNING,elapsed=720,pwm=160,enc=315,delta=190,invalid=0
```

字段含义：

- `tick`：STM32上电毫秒数。
- `state`：`WAITING`、`RUNNING`、`COMPLETE`、`ABORTED`、`STALL_FAULT`或`INIT_FAULT`。
- `elapsed`：本次M3运行时间，单位ms。
- `pwm`：当前测试命令，运行时为160，停车时为0；PWM周期为1049。
- `enc`：M3编码器累计计数。
- `delta`：从按下PB3启动到当前的编码器增量。
- `invalid`：PC8/PC9正交解码发现的非法跳变累计数；理想情况下保持0。

RDK读取程序不依赖pyserial，默认读取已实测链路 `/dev/ttyS1`：

```bash
sudo python3 /home/sunrise/m3_uart_monitor.py --port /dev/ttyS1
```

按 `Ctrl+C` 只会退出终端监视，不会向STM32发送停车命令，也不能代替物理断电。

## 构建和电脑端测试

Keil 工程：

```text
tests/motor_m3_single_3s/stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

主机测试：

```powershell
powershell -ExecutionPolicy Bypass -File tests/motor_m3_single_3s/tests/run_host_test.ps1
```

预期构建产物：

```text
tests/motor_m3_single_3s/stm32_firmware/MDK-ARM/stm32_firmware/motor_m3_single_3s.hex
```

2026-08-12 已使用Keil ARM Compiler 5.06 update 5全量构建，结果为0 Error、
0 Warning。只允许使用本目录生成的 `motor_m3_single_3s.hex`，不得沿用M4或旧双电机HEX。
当前HEX的SHA-256为：

```text
7827553702724B30909407DD866BB67FC855D5E94C3EA287EE2B334520DE934A
```

## 实车步骤

1. 先断开电机动力和舵机 BEC，仅保留 STM32 逻辑电源及 ST-Link。
2. 确认动力线只连接 M3，M3编码器接到对应接口；编码器优先使用3.3 V。
3. 打开本目录的 Keil 工程，全量重新构建并烧录，不得使用旧双电机 HEX。
4. 烧录后不要接动力，复位并测量 PA6、PA7、PC4 均保持低电平。
5. 将四个轮子全部可靠架空，固定车体，人员守在物理断电开关旁。
6. 使用有限流功能的12 V电源；初始限流值根据电源和驱动能力保守设置。
7. 接通动力后等待，确认M3不会自动转动；短按一次PB3启动测试。
8. 观察M3左前轮实际旋向，记录3秒后的编码器增量、`invalid`、电源峰值电流、异响和温升。
9. 自动停车后先断开动力，再读取以下Keil Watch变量：
   - `g_motor_m3_single_state`
   - `g_motor_m3_single_elapsed_ms`
   - `g_motor_m3_single_encoder_total`
   - `g_motor_m3_single_run_delta`
   - `g_motor_m3_single_invalid_transitions`
10. 需要再次测试必须复位；若要测试反向，先断开动力并修改明确的方向宏后重新构建。

## 预期结果

- PB3前M3不动，其他电机始终不动。
- PB3后只有M3运行，3000 ms内自动停车。
- `g_motor_m3_single_run_delta` 非零；其正负号和实物旋向记入测试记录。
- 由于电机与编码器共用排线，不执行破坏性断线测试；400 ms停转路径由主机测试覆盖。
- RDK终端每100 ms显示一行遥测；完成后显示 `state=COMPLETE`、`elapsed=3000`和`pwm=0`。

## 异常停止

出现方向异常、轮子不转、剧烈振动、异响、过流、接头发热、冒烟或快速温升时，
立即物理切断电机动力电源或整车总电源。PB3/PB4/PB5、复位、调试器暂停和
串口命令都不能作为唯一急停手段。
