# 独立舵机台架测试

这是与正式机器人状态机分离的单文件 STM32F405 舵机测试程序。
它不依赖 `wangdi_duoji` 中的测试逻辑，也不会修改正式
`stm32_firmware`。

当前目录下已经生成：

- `build/servo_bench_test.axf`
- `build/servo_bench_test.hex`

可使用 ST-Link/Keil 烧录该 HEX。烧录前仍应先确认控制板确实使用
8 MHz 外部晶振，并确认测试信号线接到 PC0。

## 默认配置

- MCU：STM32F405RGT6
- 外部晶振：8 MHz
- 系统时钟：168 MHz
- 输出口：`PC0`
- `PC1`：保持低电平
- 舵机周期：20 ms（50 Hz）
- 上电目标：1500 μs
- 等待时间：2 s
- 自动慢扫：1300～1700 μs
- 步进：每 50 ms 改变 10 μs

若要测试 PC1，把 `main.c` 中的：

```c
#define SERVO_SIGNAL_PIN GPIO_PIN_0
```

改为：

```c
#define SERVO_SIGNAL_PIN GPIO_PIN_1
```

## Keil 工程接入

新建 STM32F405RGT6 工程后：

1. 加入本目录的 `main.c`。
2. 使用仓库 `stm32_firmware/Drivers` 中的 CMSIS 和 STM32F4 HAL。
3. 启用以下 HAL 源文件：
   - `stm32f4xx_hal.c`
   - `stm32f4xx_hal_cortex.c`
   - `stm32f4xx_hal_flash.c`
   - `stm32f4xx_hal_flash_ex.c`
   - `stm32f4xx_hal_flash_ramfunc.c`
   - `stm32f4xx_hal_gpio.c`
   - `stm32f4xx_hal_pwr.c`
   - `stm32f4xx_hal_pwr_ex.c`
   - `stm32f4xx_hal_rcc.c`
   - `stm32f4xx_hal_rcc_ex.c`
   - `stm32f4xx_hal_tim.c`
   - `stm32f4xx_hal_tim_ex.c`
4. 加入标准的 `startup_stm32f405xx.s` 和
   `system_stm32f4xx.c`。
5. 工程宏定义加入 `STM32F405xx` 和 `USE_HAL_DRIVER`。
6. 使用仓库正式工程的 `stm32f4xx_hal_conf.h`。

本测试不复制 HAL/CMSIS，以免仓库再次出现整套驱动快照。

## 上电与接线

1. 首次测试必须把舵机与方框连杆脱开。
2. 舵机使用符合铭牌电压的独立 BEC 或限流电源。
3. BEC 地、舵机地和 STM32 地必须共地。
4. 信号线接 PC0；如果修改了宏，则接 PC1。
5. 禁止把舵机直接连接满电 3S 电池。
6. 先不接舵机，用示波器确认输出为约 50 Hz、1500 μs。
7. 波形正确后再接舵机观察小范围慢扫。

## 尚未标定

1300～1700 μs只是保守测试范围，并不代表舵机或机构的最终安全范围。
旋转方向、真实中位、机械限位、电流和温升都需要实物测量。

出现抖动、异响、堵转、电流突增或快速温升时，立即切断舵机 BEC
电源。不能只依赖复位 STM32。
