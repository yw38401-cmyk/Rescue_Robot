# 四轮全速5秒架空测试

本目录是隔离测试工程，不是比赛固件。四轮必须可靠架空，禁止直接落地全速运行。

| 电机 | 位置 | PWM | 前进方向 | 编码器 | 前进符号 |
| --- | --- | --- | --- | --- | --- |
| M1 | 左后 | PA0/TIM5_CH1 | PA1高、PA2低 | PB14/PB15，EXTI软件正交 | 负 |
| M2 | 右后 | PA5/TIM2_CH1 | PA3低、PA4高 | PC6/PC7，TIM8 | 正 |
| M3 | 左前 | TIM3_CH1 | PA7高、PC4低 | PC8/PC9，EXTI软件正交 | 负 |
| M4 | 右前 | TIM3_CH4 | PC5低、PB0高 | PA8/PA9，TIM1 | 正 |

## 动作与安全逻辑

- 上电和复位后四轮停车，必须按PB3才启动。
- 0～500 ms：四轮PWM由0线性增加到`1049/1049`。
- 500～5500 ms：四轮保持`1049/1049`整整5000 ms。
- 5500 ms：清零四路PWM和八个方向输出，进入`COMPLETE`，不自动重启。
- 运行中再次按PB3或按PB4/PB5，立即统一停车并进入`ABORTED`。
- 任一轮启动600 ms内绝对增量小于20，或连续600 ms没有新计数，报告对应`M1_STALL`～`M4_STALL`并统一停车。
- UART4每100 ms输出`FULL5`遥测；RDK监视器显示时间、当前PWM和四路编码器。

12 V下的实际空载转速、电流和温升尚未测定。满PWM不等于厂家7.4 V额定400 RPM，必须架空、有人值守，并把物理电源开关作为急停。

## 构建结果

Keil ARM Compiler 5.06 update 5全量构建：0 Error、0 Warning。

```text
HEX: stm32_firmware/MDK-ARM/stm32_firmware/motor_four_full_speed_5s.hex
SHA-256: F19665AD0378ECEE0AD28AFCB38FDF36A7569FFB04A6EDCAF9EB5878D5B48C58
```

## 经RDK远程烧录

先在Windows PowerShell、仓库根目录上传三个文件：

```powershell
scp -O ".\tests\motor_four_full_speed_5s\stm32_firmware\MDK-ARM\stm32_firmware\motor_four_full_speed_5s.hex" ".\tests\motor_four_full_speed_5s\rdk\motor_four_full_speed_uart_monitor.py" ".\tests\motor_four_full_speed_5s\rdk\flash_and_monitor.sh" sunrise@10.60.190.204:/home/sunrise/
```

然后在RDK终端执行：

```bash
chmod +x /home/sunrise/flash_and_monitor.sh
/home/sunrise/flash_and_monitor.sh
```

脚本使用ST-Link和OpenOCD校验烧录、复位STM32，然后读取默认串口`/dev/ttyS1`。其他串口可作为第一个参数传入。烧录复位后固件仍保持停车；必须确认四轮架空，再接通12 V动力并按PB3。

## 通过条件

- 斜坡结束后遥测显示`pwm=1049/1049`，并保持约5000 ms。
- M1/M3增量为负，M2/M4为正，四轮均相对车头向前。
- `elapsed=5500`时进入`COMPLETE`且PWM清零。
- `inv1`和`inv3`应接近0；记录四轮计数、电源电流、异响和温升。

出现反转、单轮不转、过流、异响、剧烈振动、接头发热、冒烟或快速温升时，立即物理切断12 V动力或整车总电源。不要依赖串口、复位键或调试器作为唯一急停。
