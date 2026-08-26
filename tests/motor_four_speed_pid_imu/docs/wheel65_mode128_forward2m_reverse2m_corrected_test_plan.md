# Mode128前进2 m—停车—倒车2 m闭合测试

## 动作与参数

1. 前进2 m：9956 counts、30→6 counts/20 ms S形、PWM上限240、左`+1.03°`恒定航向目标。
2. 四轮PWM0、方向脚全低停车800 ms。
3. 重新以当前IMU航向和编码器建立基准，切换倒车方向。
4. 倒车2 m：9956 counts，前段左`+2.50°`，最后3000 counts按剩余距离线性回到0°；末端差速权限随基础速度下降，保证单轮目标不低于6 counts/20 ms。

前进参数来自Mode87重复测试；倒车参数来自Mode127。Mode128不是旧Mode125的零航向倒车。

## 固件

- mode：128
- phase：前进90、停车91、倒车92
- 运行硬超时：30000 ms
- HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_forward2m_pause_reverse2m_corrected_65mm_remote.hex`
- 大小：82266 bytes
- SHA-256：`E08664EDED57BAB55B9E9A57BD9C0E6BB193848993FA90E952FB67FAF9F77F01`

## 实车记录

- 前进停止点：纵向距离；横向左/右偏。
- 最终返回点：相对起点前/后误差；车前与车后相对原中心线的左/右横移。
- 观察停车段是否确实静止约800 ms、换向是否无冲击。

正常完成应为`state=3,mode=128,phase=92`且四PWM为0。方向错误、快速出线、换向冲击、堵转或异响时立即PB5；监视端Ctrl+C会发送急停，必要时切断12 V电机电源。
