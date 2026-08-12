# STM32 双电机候选前进20秒独立测试

本目录是一个可以单独用 Keil 打开的有人值守电机台架测试工程，不修改正式 `stm32_firmware/`，也不是比赛固件。

## 重要限制

仓库现有实测只确认：

- M3是左轮：方向A在外侧观察顺时针、编码器负计数；方向B相反、编码器正计数。
- M4是右轮：方向A在外侧观察顺时针、编码器负计数；方向B相反、编码器正计数。
- 两轮必须在各自外侧观察呈相反旋转方向，底盘才会沿同一直线滚动。

2026-08-04架空实测已确认：原组合`M3方向A + M4方向B`相对实际车头是倒车。因此本工程已同时反转为`M3方向B + M4方向A`。新组合从实测倒车方向反推为前进，但重新烧录后仍必须先执行1秒架空检查，确认无误后才可按第二次PB3。

本工程只允许车轮可靠架空测试。当前没有正式通信看门狗、低电压、完整堵转策略、碰撞保护或闭环纠偏，不得直接用于落地连续前进。

## 默认行为

- 上电、复位和错误状态下，两路PWM为0，四个方向引脚为低。
- PWM硬限制为 `160/1049`，约15%占空比。
- 第一次短按PB3：两轮按候选直行方向运行1秒，用于确认方向和编码器符号，然后自动停车。
- 只有1秒检查通过后，第二次短按PB3才运行20秒。
- 20秒到时先清零PWM和方向输出，再进入完成状态；每次上电只允许完整运行一次。
- 运行中再次短按PB3会锁止停车。
- PB4或PB5检测到原始低电平时立即锁止停车，不等待消抖。
- 任一路编码器连续500 ms没有变化时锁止停车，状态变为 `STALL_FAULT`。
- 1秒检查结束时，M3计数必须为正、M4计数必须为负，否则进入 `DIRECTION_FAULT`，不允许进入20秒阶段。
- 全部计时使用 `HAL_GetTick()`；没有 `HAL_Delay()`、阻塞式串口或中断耗时日志。

## 按键

| 按键 | 引脚 | 测试用途 |
| --- | --- | --- |
| PB3 | `KEY_START` | 第一次按下做1秒方向检查；第二次按下做20秒；运行中按下立即锁止 |
| PB4 | `KEY_RED` | 原始低电平立即锁止停车 |
| PB5 | `KEY_BLUE` | 原始低电平立即锁止停车 |

三个按钮均为内部上拉、按下接地。PB10板载KEY1不参与本测试。

## 方向和引脚

默认候选组合定义在：

`stm32_firmware/Core/Inc/motor_forward_20s_test.h`

```c
#define MOTOR_FORWARD_20S_M3_DIRECTION -1
#define MOTOR_FORWARD_20S_M4_DIRECTION  1
```

其中：

- `+1`：IN1高、IN2低，方向A。
- `-1`：IN1低、IN2高，方向B。
- M3 PWM：TIM3 CH1。
- M4 PWM：TIM3 CH4。
- M3编码器：PC8/PC9双边沿EXTI软件正交解码。
- M4编码器：PA8/PA9、TIM1硬件编码器模式。

原来已经实测为倒车的组合是：

```c
#define MOTOR_FORWARD_20S_M3_DIRECTION  1
#define MOTOR_FORWARD_20S_M4_DIRECTION -1
```

修改后必须重新运行主机测试并重新构建，不得在电机通电时修改或暂停程序。

## Keil工程

打开：

```text
tests/motor_forward_20s/stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

工程复用仓库正式 `stm32_firmware/Drivers` 中的 HAL/CMSIS，没有复制第三方驱动。系统时钟沿用已在实板测试中稳定启动的16 MHz HSI；不初始化RTC/LSE。

预期HEX：

```text
tests/motor_forward_20s/stm32_firmware/MDK-ARM/stm32_firmware/motor_forward_20s.hex
```

已验证构建：Keil ARM Compiler 5.06 update 5，0 Error、0 Warning；Code 10436、RO-data 464、RW-data 88、ZI-data 2136字节。

## 主机测试

在仓库根目录运行：

```powershell
powershell -ExecutionPolicy Bypass -File tests/motor_forward_20s/tests/run_host_test.ps1
```

测试覆盖：默认停车、候选方向输出、1秒检查、编码器方向判定、第二次确认、19999 ms继续运行、20000 ms自动停车、500 ms停转保护和PB4立即锁止。

## 远程上传和烧录

Windows PowerShell：

```powershell
scp -O ".\tests\motor_u300_1s_diagnostic\stm32_firmware\MDK-ARM\stm32_firmware\motor_u300_1s_diagnostic.hex" sunrise@192.168.1.204:/home/sunrise/
```

RDK：

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/motor_forward_20s.hex verify reset exit"
```

## 实车台架步骤

1. 断开电机动力电源，烧录固件。
2. 可靠架空两只驱动轮，确保车体不会因振动落下；舵机BEC保持断开。
3. 复位后确认两路PWM为0、四个方向输出为低。
4. 接通带限流的电机电源，人员保持在物理断电开关旁。
5. 先短按PB3，只执行1秒检查。确认M3左轮外侧观察逆时针、M4右轮外侧观察顺时针，并确认这相对实际车头确实是前进。
6. 如果方向不正确，切断动力电源，不要按第二次PB3；修改两侧方向并重新构建。
7. 方向正确后，在仍然架空的条件下第二次短按PB3，执行20秒测试。
8. 记录实际停止时间、两路编码器增量、电池电压、电流、驱动芯片和电机温升。
9. 测试中按PB4或PB5，验证能够立即停车；锁止后必须复位才能重新测试。

## Keil Watch变量

- `g_motor_forward_20s_state`
- `g_motor_forward_20s_elapsed_ms`
- `g_motor_forward_20s_m3_encoder_total`
- `g_motor_forward_20s_m4_encoder_total`
- `g_motor_forward_20s_last_m3_delta`
- `g_motor_forward_20s_last_m4_delta`
- `g_motor_forward_20s_m3_invalid_transitions`

电机运行时禁止暂停CPU、单步或设置会命中的断点，否则软件超时和停转保护也会暂停。

## 尚未验证和风险

- 原组合已实测为倒车；反转后的新组合尚未完成重新烧录和1秒前进确认。
- 20秒连续运行、电流、温升、驱动芯片负载和机械振动尚未实测。
- 500 ms保护只检测编码器是否继续变化，无法可靠识别打滑，也不能替代物理断电。
- 固定开环PWM不会自动纠正左右电机差异，不保证直线。
- `160/1049`只在既往架空短时测试中能让两台电机起转，不代表落地负载足够或安全。

## 异常时安全停止

出现方向错误、剧烈振动、异响、过流、冒烟、快速温升或车体可能跌落时，立即物理切断电机动力电源或整车总电源。PB3/PB4/PB5、复位键、SSH命令和调试器暂停均不能作为唯一急停方式。
