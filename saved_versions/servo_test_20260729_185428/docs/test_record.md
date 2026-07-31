# 舵机独立测试记录

## 2026-07-29：创建安全按键标定版本

### 版本范围

- [x] 新版本保存在 `saved_versions/servo_test_20260729_185428/`。
- [x] 未覆盖正式 `stm32_firmware/`。
- [x] 未覆盖 `saved_versions/wangdi_duoji/` 等历史快照。
- [x] HAL/CMSIS通过相对路径复用正式工程的 `Drivers`。
- [x] 包含README、测试记录、CubeMX `.ioc`、Keil工程、源码、HEX和构建日志。

### 静态安全检查

- [x] 上电默认 `g_servo_test_enabled = 0`，PC0和PC1均输出低电平。
- [x] 默认只允许PC0输出，PC1持续保持低电平。
- [x] 只有PB3有效按下后才开始输出1500 μs中位脉冲。
- [x] PB4/PB5单次调整10 μs。
- [x] 脉宽硬限幅为1300–1700 μs。
- [x] PB4+PB5同时按下后锁止，复位前不能再次启用。
- [x] 初始化失败和 `Error_Handler()` 均先停止TIM5并拉低两路输出。
- [x] 按键使用30 ms非阻塞消抖。
- [x] 中断回调中没有 `HAL_Delay()`、串口输出或阻塞操作。
- [x] TIM5采用帧更新和内部比较事件，每秒约100次中断。
- [x] HSI 16 MHz、无HSE/LSE/PLL；TIM5为1 MHz计数、20 ms帧。

### 构建结果

- 编译器：ARM Compiler 5.06 update 5（build 528）。
- Keil Rebuild：0 Error、0 Warning。
- 程序大小：Code 9932、RO-data 448、RW-data 20、ZI-data 2188字节。
- HEX：`stm32_firmware/MDK-ARM/servo_test.hex`。
- 日志：`stm32_firmware/MDK-ARM/servo_test_build.log`。

### 待实物记录

| 项目 | PC0结果 | PC1结果 | 备注 |
| --- | --- | --- | --- |
| 物理接口/机构对应 | TODO | TODO | 方框或云台 |
| 未启用时输出低 | TODO | TODO | 示波器确认 |
| 20 ms帧周期 | TODO | TODO | 记录实测周期 |
| 1500 μs脉宽 | TODO | TODO | 记录实测脉宽 |
| PB4调整方向 | TODO | TODO | 机构运动方向 |
| PB5调整方向 | TODO | TODO | 机构运动方向 |
| 无负载安全最小脉宽 | TODO | TODO | 不得顶死 |
| 无负载安全最大脉宽 | TODO | TODO | 不得顶死 |
| 峰值/稳态电流 | TODO | TODO | 记录供电电压 |
| 5分钟温升 | TODO | TODO | 舵机、BEC、控制板 |
| PB4+PB5锁止 | TODO | TODO | 输出是否立即变低 |

### 未通过完成标准的项目

- [ ] 示波器或逻辑分析仪确认时序。
- [ ] 舵机拆连杆、限流供电下完成单模块测试。
- [ ] 冻结PC0/PC1与机构映射。
- [ ] 冻结每个机构的方向、软限位和机械硬限位。
- [ ] 将已确认结果同步到根目录 `docs/test_record.md`。

在上述实物项目完成前，本版本状态为“编译通过，待硬件验证”，不得标记为
舵机功能完成，也不得作为比赛固件使用。

### 异常停止

立即切断舵机动力电源或整车总电源。只有确认MCU仍正常运行时，才可把同时按住
PB4+PB5作为辅助软件停止方式；不得只依赖软件停止。
