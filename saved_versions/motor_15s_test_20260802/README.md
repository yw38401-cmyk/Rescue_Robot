# STM32电机连续运行15秒Keil测试版本

本目录是独立、可用Keil打开的有人值守电机台架测试工程，不是正式比赛固件。正式`stm32_firmware/`没有被本版本覆盖。

## 默认行为

- 上电后M3、M4的PWM和四个方向输出均为0。
- PB3稳定按下30 ms后，只启动M3左轮方向A。
- PWM固定限制为`160/1049`，约15%占空比。
- 从接受启动按下沿起连续运行15000 ms，到时先停车再进入完成状态。
- PB4或PB5检测到低电平时立即锁止停车，复位前不能再次启动。
- 每次上电只允许运行一次；完成后再次按PB3无效。
- 不使用`HAL_Delay()`、阻塞式串口或中断耗时处理。

方向A是`M3_IN1=1、M3_IN2=0`的电气方向。既往架空实测中，M3对应左轮，从车体外侧观察为顺时针；本测试仍需现场复核，不能把方向A直接解释为整车前进。

## Keil工程

打开：

```text
stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

工程保存本测试所需的CubeMX生成代码、启动文件和测试源码，通过相对路径复用仓库正式`stm32_firmware/Drivers`中的HAL/CMSIS，未再次复制整套驱动。因此本目录必须保持在当前仓库的`saved_versions/`下构建。

本测试沿用已在电机台架上能够启动的16 MHz HSI，`main.c`不初始化RTC；Keil工程也不包含RTC源文件。随附`.ioc`只作为引脚和外设基线参考，直接用CubeMX重新生成可能恢复HSE/PLL及RTC配置，重新生成前必须先复核时钟树和本板实测结果。

测试源码：

- `stm32_firmware/Core/Src/motor_15s_test.c`
- `stm32_firmware/Core/Inc/motor_15s_test.h`
- `stm32_firmware/Core/Src/main.c`

Keil Watch变量：

- `g_motor_15s_test_state`
- `g_motor_15s_test_elapsed_ms`

## 修改目标或方向

在`motor_15s_test.h`中修改：

```c
#define MOTOR_15S_TEST_TARGET       MOTOR_15S_TEST_TARGET_M3
#define MOTOR_15S_TEST_DIRECTION    1
#define MOTOR_15S_TEST_PWM_COUNTS   160U
```

目标可改为M4或双电机。双电机使用相同电气方向不代表整车直行，必须架空确认左右轮实际方向。未经电流和温升测试不得直接提高PWM或延长运行时间。

## 主机测试

```powershell
powershell -ExecutionPolicy Bypass -File saved_versions/motor_15s_test_20260802/tests/run_host_test.ps1
```

该测试验证默认停车、PB3单次启动、14999 ms继续运行、15000 ms自动停车、完成后禁止重启和PB4立即锁止；不能替代Keil构建或实车波形、电流和温升检查。

## 实车步骤

1. 断开电机动力电源，只给STM32逻辑供电并烧录本工程生成的HEX。
2. 可靠架空车轮，复位后确认TIM3 CH1/CH4为0，M3/M4四个方向脚为低。
3. 使用带限流的电机电源，设置保守电流限制后再接通动力。
4. 先短按PB3启动，再在15秒内按PB4或PB5，验证能够立即锁止停车。
5. 复位后重新启动，完成一次完整15秒运行，记录停止时间、编码器计数、电流和温升。
6. 测试结束后切断电机动力，不得让本固件用于车轮落地或无人值守运行。

出现方向错误、车体晃动、异响、过流、冒烟或快速温升时，立即物理切断电机动力电源或整车总电源。PB4/PB5、复位键和调试器暂停不能作为唯一急停方式。
