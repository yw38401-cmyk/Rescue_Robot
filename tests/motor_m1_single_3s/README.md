# M1 左后单电机 3 秒安全测试

本目录是与正式`stm32_firmware/`隔离的独立工程，只用于M1左后MG310电机架空检查，不是比赛固件。

## 硬件映射

| 项目 | 参数/映射 |
| --- | --- |
| 电机 | MG310，额定7.4 V / 400 RPM，宽电压7～13 V，本次动力电压12 V |
| 车轮 | 标称直径48 mm |
| 电机位置 | M1左后 |
| M1 PWM | PA0 / TIM2_CH1 |
| M1 IN1 / IN2 | PA1 / PA2 |
| M1编码器插座 | JP500（编码器1） |
| M1编码器信号 | PB14 / PB15，双边沿EXTI软件正交解码 |
| 编码器参数 | 霍尔编码器，13 PPR，3.3～5 V |

三路独立边沿实测得到PB13始终为0、PB14与PB15最终均为2682，确认JP500实际信号为PB14/PB15。此前TIM12模式为0计数属于定时器路径未工作；双边沿EXTI软件正交复测连续稳定且`invalid=0`，M1向前计数符号确认为负。

## 固件行为

1. 上电、复位和初始化期间M1～M4全部停车，PA5（M2 PWM）保持GPIO低电平。
2. PB3稳定按下30 ms后才启动，绝不自动运行。
3. 只启动M1的TIM2_CH1，PWM限制为`160/1049`，约15.3%。
4. 方向A（PA1高、PA2低）已架空实测为相对车头前进；方向B为反向。
5. 最多运行3000 ms；到时PWM和全部方向脚清零并锁存`COMPLETE`。
6. 启动400 ms内正交绝对增量少于20，或之后连续400 ms无新计数，进入`STALL_FAULT`并停车。
7. 再次按PB3或按下PB4/PB5，立即进入`ABORTED`并停车。
8. UART4以115200 8N1、每100 ms非阻塞发送遥测：

```text
M1,tick=1250,state=RUNNING,elapsed=720,pwm=160,enc=315,delta=300,invalid=0
```

## 构建与传输

Keil工程：

```text
tests/motor_m1_single_3s/stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

预期HEX：

```text
tests/motor_m1_single_3s/stm32_firmware/MDK-ARM/stm32_firmware/motor_m1_single_3s.hex
```

2026-08-12使用Keil ARM Compiler 5.06 update 5全量构建通过：0 Error、0 Warning。HEX SHA-256：

```text
216525AAAA63753D9F88603C22262D06D3AE90DEFEA2FBA845EF447BFDD54BC8
```

Windows PowerShell传输：

```powershell
scp -O ".\tests\motor_m1_single_3s\stm32_firmware\MDK-ARM\stm32_firmware\motor_m1_single_3s.hex" ".\tests\motor_m1_single_3s\rdk\m1_uart_monitor.py" sunrise@10.60.190.204:/home/sunrise/
```

## 实车步骤

1. 断开电机动力，只保留STM32逻辑电源或ST-Link。
2. 确认M1是左后电机，编码器排线接JP500；禁止带电插拔或拆分排线。
3. 四轮可靠架空，固定车体，人员守在物理总断电开关旁。
4. 烧录本目录新生成的HEX；未按PB3时确认全部电机静止。
5. 在RDK运行`sudo python3 /home/sunrise/m1_uart_monitor.py --port /dev/ttyS1`。
6. 接通具有限流功能的12 V动力，短按一次PB3。
7. 已确认只有M1左后轮向前，3秒`delta=-5132`、`invalid=0`；后续仅在硬件或接线改变后重复本测试。
8. 若方向错误或编码器不变化，立即物理断电，不要重复运行。

## 异常停止

出现其他电机动作、轮子不转、剧烈振动、过流、接头发热、冒烟或快速温升时，立即物理切断电机动力或整车总电源。按钮、复位、终端退出和调试器暂停不能作为唯一急停手段。
