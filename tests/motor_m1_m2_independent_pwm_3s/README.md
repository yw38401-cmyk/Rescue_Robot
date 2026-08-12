# M1/M2 独立硬件 PWM 3 秒架空测试

本目录是与正式`stm32_firmware/`隔离的诊断工程，不是比赛固件。目标是实车确认两个后轮可由不同定时器、不同占空比独立控制。

## 已确认映射

| 项目 | M1左后 | M2右后 |
| --- | --- | --- |
| PWM | PA0 / TIM5_CH1 | PA5 / TIM2_CH1 |
| 本次PWM | 160/1049 | 240/1049 |
| 前进方向 | PA1高、PA2低 | PA3低、PA4高 |
| 编码器 | JP500，PB14/PB15，EXTI软件正交 | JP501，PC6/PC7，TIM8硬件正交 |
| 前进符号 | 负 | 正 |

PA0和PA5都能复用为TIM2_CH1，因此不能用同一个TIM2通道独立调速；STM32F405复用表同时给出PA0支持TIM5_CH1。本测试将PA0改用TIM5_CH1，PA5保留TIM2_CH1。

## 安全行为

1. 上电默认M1～M4全部停车，必须短按PB3才运行。
2. 只允许M1/M2前进，M3/M4 PWM和方向持续为0。
3. M1与M2分别使用160和240占空比，最多运行3000 ms。
4. 任一编码器启动400 ms内绝对增量小于20，或连续400 ms无新计数，立即同时停车并报告对应故障。
5. 再次按PB3或按下PB4/PB5，立即同时停车。
6. UART4每100 ms输出两路PWM、编码器、增量及M1无效正交跳变。

## 构建

Keil工程：

```text
tests/motor_m1_m2_independent_pwm_3s/stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

HEX：

```text
tests/motor_m1_m2_independent_pwm_3s/stm32_firmware/MDK-ARM/stm32_firmware/motor_m1_m2_independent_pwm_3s.hex
```

2026-08-12使用Keil ARM Compiler 5.06 update 5构建通过：0 Error、0 Warning。HEX SHA-256：

```text
45E0BB16196F2C203A94AC269BD067267EA59009C61EFFF171DBD2D5A4AB2E83
```

Windows PowerShell传输：

```powershell
scp -O ".\tests\motor_m1_m2_independent_pwm_3s\stm32_firmware\MDK-ARM\stm32_firmware\motor_m1_m2_independent_pwm_3s.hex" ".\tests\motor_m1_m2_independent_pwm_3s\rdk\motor_pair_uart_monitor.py" sunrise@10.60.190.204:/home/sunrise/
```

## 实车判据

- M1左后和M2右后必须都相对车头向前，M3/M4不得动作。
- 遥测必须显示`pwm1=160`、`pwm2=240`。
- M1的`delta1`应连续为负，M2的`delta2`应连续为正。
- M2使用更高占空比，转速及3秒绝对增量应明显高于M1；若两轮表现相同，不能判定独立PWM通过。
- `invalid1`应接近0，3000 ms后状态应为`COMPLETE`且两路PWM归零。

出现其他电机动作、任一轮反向、过流、异响、剧烈振动、接头发热或快速温升时，立即物理切断12 V动力或整车总电源。
