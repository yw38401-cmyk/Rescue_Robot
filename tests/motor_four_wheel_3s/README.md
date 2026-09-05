# 四轮同时前进3秒架空安全测试

本目录是隔离测试工程，不是比赛固件。入口文件为
`stm32_firmware/Core/Src/straight_forward_3s_test.c`，四轮必须可靠架空，禁止落地运行。

| 电机 | 位置 | PWM | 前进方向 | 编码器 | 前进符号 |
| --- | --- | --- | --- | --- | --- |
| M1 | 左后 | PA0/TIM5_CH1 | PA1高、PA2低 | PB14/PB15，EXTI软件正交 | 负 |
| M2 | 右后 | PA5/TIM2_CH1 | PA3低、PA4高 | PC6/PC7，TIM8 | 正 |
| M3 | 左前 | TIM3_CH1 | PA7高、PC4低 | PC8/PC9，EXTI软件正交 | 负 |
| M4 | 右前 | TIM3_CH4 | PC5低、PB0高 | PA8/PA9，TIM1 | 正 |

四轮均使用`160/1049`，约15.3%。上电默认停车，PB3消抖30 ms后启动；再次按PB3或按PB4/PB5立即四轮全停。任一轮启动400 ms内绝对增量小于20，或连续400 ms无计数，都会报告对应`M1_STALL`～`M4_STALL`并统一停车。最多运行3000 ms。

Keil/Q5构建：0 Error、0 Warning。HEX SHA-256：

```text
B015B6643A6C6FD77D10206321E265D573230FF52667C0A2FFE4A5EECC44F1F3
```

Windows PowerShell本机构建：

```powershell
& "C:\Keil_v5\UV4\UV4.exe" -b ".\tests\motor_four_wheel_3s\stm32_firmware\MDK-ARM\stm32_firmware.uvprojx" -j0 -o ".\tests\motor_four_wheel_3s\stm32_firmware\MDK-ARM\keil_straight_forward_3s_build.log"
Get-FileHash ".\tests\motor_four_wheel_3s\stm32_firmware\MDK-ARM\stm32_firmware\motor_four_wheel_3s.hex" -Algorithm SHA256
```

如从RDK上的ST-Link烧录，先把HEX复制到RDK，再执行：

```bash
sha256sum /home/sunrise/motor_four_wheel_3s.hex
sudo robot-mode stop || true
sudo systemctl stop robot-gateway.service || true
sudo openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program /home/sunrise/motor_four_wheel_3s.hex verify reset exit"
```

OpenOCD必须显示`Verified OK`，并核对哈希为上面的值。该HEX只适合架空测试；完成后必须烧回正式USB固件HEX。

实车通过条件：四轮均相对车头向前；M1/M3增量为负，M2/M4为正；`inv1`和`inv3`接近0；3000 ms进入`COMPLETE`且PWM清零。四轮相同PWM但空载转速不必完全一致，应记录差异供后续闭环控制使用。

出现任一轮反转、其他机构动作、过流、异响、剧烈振动、接头发热或快速温升时，立即物理切断12 V动力或整车总电源。
