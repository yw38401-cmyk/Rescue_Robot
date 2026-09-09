# PC0舵机135°中位保持固件测试记录

## 2026-09-09：代码与构建

- [x] 用户确认目标为135°电气中位，不是105°初始作业姿态。
- [x] PC0/JP307固定输出20 ms周期、1500 μs高电平目标。
- [x] 烧录/复位后自动使能，无按键入口和动作状态机。
- [x] PC1/JP308在初始化、主循环和TIM5更新中均保持低电平。
- [x] 程序未初始化TIM2、TIM3等电机PWM定时器；电机方向默认低。
- [x] 初始化失败和`Error_Handler()`关闭TIM5中断并拉低PC0/PC1。
- [x] 定时器回调内没有`HAL_Delay()`、阻塞串口或日志输出。
- [x] Python静态专项7项通过。
- [x] Keil ARM Compiler 5.06 update 6构建0 Error、0 Warning。
- [x] 程序大小：Code 6844、RO-data 440、RW-data 24、ZI-data 2064字节。
- [x] HEX：`stm32_firmware/MDK-ARM/stm32_firmware/pc0_servo_center_135deg.hex`。
- [x] SHA-256：`2BB83776DDE355652B075035903EE443A6A70EBB957B8BFA6FBB7C566C49DB1B`。

## 实物待验证

- [ ] ST-Link下载后的Verify结果。
- [ ] 示波器实测PC0周期约20 ms、高电平约1500 μs。
- [ ] PC1持续低电平以及四个电机不动作。
- [ ] PC0舵机实际到达135°电气中位，无机械干涉、堵转或异响。
- [ ] BEC电压、稳态电流、5分钟温升和持续保持抖动。

异常时立即切断舵机BEC或整车总电源；调试器暂停和复位不能代替物理断电。

## 2026-09-09：测试结束并恢复正式固件

- [x] PC0中位功能由用户确认正常。
- [x] 随后通过RDK端ST-LINK/V2烧回`stm32_pivot_odom_fix_20260903_ac6.hex`。
- [x] 正式HEX哈希与项目记录一致，OpenOCD返回`Verified OK`并复位目标。
- [x] `/dev/ttyACM0`重新出现，统一网关恢复active/running且`NRestarts=0`。
