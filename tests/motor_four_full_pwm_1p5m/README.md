# 四轮满PWM向前1.5米测试

## 2026-08-25：65 mm轮、3 m场地分档测试

- 新工程：`stm32_firmware/MDK-ARM/motor_four_pwm_sweep_65mm.uvprojx`；新HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_four_pwm_sweep_65mm.hex`。它与原FULL15并存，不改变原10601 counts历史HEX。
- 单向前进档位依次为`80/120/160/240/320/480/640/800/1049`。每档由PB3单独启动，完成后四路PWM和方向脚全零并进入`WAIT_NEXT`；人工把车搬回起点后再次按PB3才运行下一档，禁止自动连续冲档。
- 各档编码器目标依次为`4000/4500/5000/6000/7000/8000/8500/9000/9000 counts`，按首轮约4.94 counts/mm只对应约0.8～1.8 m的场地规划值，不是距离标定常量。剩余2500 counts时按距离把当前档PWM降向80，到点统一停车，500 ms起步斜坡保留。
- PB3运行中再次按下、PB4、PB5、逐轮600 ms无反馈及20 s硬超时仍统一锁止停车；PWM上限仍硬限制1049。第一轮必须四轮可靠架空跑完9档，确认`PWM65`档位、方向、逐档停车、最终`COMPLETE`和编码器无非法跳变；之后才从80档开始逐档落地。
- 主机测试同时覆盖原FULL15、65 mm分档状态机、末段降PWM、PB4急停和`PWM65`遥测。Keil ARMCC5 V5.06u5重建0 Error、0 Warning，Code 12300、RO-data 524、RW-data 72、ZI-data 2512；HEX SHA-256为`072262F615CE3FF67E2E816A1AB3A3DD927D824D90DB60F2590CD55596BCC63F`。架空与落地均待实车验证。

本目录是隔离测试工程，不是比赛固件。测试时必须预留至少3米无障碍直线路面，并由一人守住PB3/PB4/PB5和总电源。

| 电机 | 位置 | PWM | 前进方向 | 编码器 | 前进符号 |
| --- | --- | --- | --- | --- | --- |
| M1 | 左后 | PA0/TIM5_CH1 | PA1高、PA2低 | PB14/PB15，EXTI软件正交 | 负 |
| M2 | 右后 | PA5/TIM2_CH1 | PA3低、PA4高 | PC6/PC7，TIM8 | 正 |
| M3 | 左前 | TIM3_CH1 | PA7高、PC4低 | PC8/PC9，EXTI软件正交 | 负 |
| M4 | 右前 | TIM3_CH4 | PC5低、PB0高 | PA8/PA9，TIM1 | 正 |

## 动作与安全逻辑

- 上电和复位后四轮停车，必须按PB3才启动。
- 0～500 ms：四轮PWM由0线性增加到`1049/1049`。
- 平均四轮绝对编码器增量达到`10601 counts`（当前48 mm轮约1.5 m）时，立即清零四路PWM和八个方向输出，进入`COMPLETE`，不自动重启。
- 15秒仍未到点则进入`ABORTED`并统一停车。
- 运行中再次按PB3或按PB4/PB5，立即统一停车并进入`ABORTED`。
- 任一轮启动600 ms内绝对增量小于20，或连续600 ms没有新计数，报告对应`M1_STALL`～`M4_STALL`并统一停车。
- UART4每100 ms输出`FULL15`遥测；RDK监视器显示时间、PWM、距离进度和四路编码器。

12 V下的实际满PWM制动距离、电流和温升尚未冻结。满PWM不等于厂家7.4 V额定400 RPM，必须有人值守，并把物理电源开关作为最终急停。

## 构建结果

Keil ARM Compiler 5.06 update 5全量构建：0 Error、0 Warning。

```text
HEX: stm32_firmware/MDK-ARM/stm32_firmware/motor_four_full_pwm_1p5m.hex
SHA-256: 363CAD49030E1A0CFE54AAEE33C538257F46C90B367628EE030D84974AA64FE0
```

## 经RDK远程烧录

先在Windows PowerShell、仓库根目录上传三个文件：

```powershell
scp -O ".\tests\motor_four_full_pwm_1p5m\stm32_firmware\MDK-ARM\stm32_firmware\motor_four_full_pwm_1p5m.hex" ".\tests\motor_four_full_pwm_1p5m\rdk\motor_four_full_speed_uart_monitor.py" ".\tests\motor_four_full_pwm_1p5m\rdk\flash_and_monitor.sh" sunrise@192.168.1.204:/home/sunrise/
```

然后在RDK终端执行：

```bash
chmod +x /home/sunrise/flash_and_monitor.sh
/home/sunrise/flash_and_monitor.sh
```

脚本使用ST-Link和OpenOCD校验烧录、复位STM32，然后读取默认串口`/dev/ttyS1`。烧录复位后固件保持停车；把车对齐起点并确认前方至少3米无障碍后再按PB3。

## 通过条件

- 斜坡结束后遥测显示`pwm=1049/1049`。
- M1/M3增量为负，M2/M4为正，四轮均相对车头向前。
- `dist>=10601`时进入`COMPLETE`且PWM清零。
- `inv1`和`inv3`应接近0；记录四轮计数、电源电流、异响和温升。

出现反转、单轮不转、过流、异响、剧烈振动、接头发热、冒烟或快速温升时，立即物理切断12 V动力或整车总电源。不要依赖串口、复位键或调试器作为唯一急停。
