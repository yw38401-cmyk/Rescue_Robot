# Mode120 倒车左90°—停—倒车右90°一次性标定

## 目的与自动序列

Mode120一次运行取得倒车左、倒车右两个小半径90°轨迹锚点，用于给转弯半径计算器补齐倒车模型。动作固定为：

1. `phase=1`：四轮倒车，左侧外轮快、右侧内轮慢，IMU相对角越过+89°硬停。
2. `phase=2`：四路PWM及八个方向脚全低800 ms。
3. `phase=3`：继续四轮倒车，左侧内轮慢、右侧外轮快，重新置零后越过−89°最终停车。

复用已通过的FF0.70、目标60°/s、内轮最低6、外轮最低20、PWM1049和90°越线停车，但四轮速度闭环改用倒车编码器符号与倒车前馈。总硬超时放宽为10秒。错误方向、逐轮堵转、IMU、低压、链路、PB5急停和最终全低停车保护保持不变。

## 构建证据

- 工程：`stm32_firmware/MDK-ARM/motor_reverse_left90_pause_reverse_right90_ff070_65mm_remote.uvprojx`
- HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_reverse_left90_pause_reverse_right90_ff070_65mm_remote.hex`
- HEX大小：85670 bytes
- SHA-256：`A1A4890807A5923AB9E5B5C17EB3C9AD92D5D2E675686DE1FC59A4B7CC74A798`
- Keil ARMCC5：0 Error、0 Warning；Code 28620、RO-data 1780、RW-data 500、ZI-data 4412。
- 完整主机回归通过；Mode120专项覆盖两段倒车方向脚、左右内外轮目标、倒车编码器符号、倒车前馈、800 ms全低停顿、两次90°越线停车、错误方向保护、堵转、PWM限幅及10秒超时。

## 落地测量

标记车体中心和初始朝向。序列完成后记录：沿原始前后轴的有符号位移、左右轴的有符号位移、最终航向；最好同时记录第一段倒车左转结束时中心位置。最终必须为`state=3`、四PWM0，且`lfault/blow/i2c/gap/drop/uerr`均为0。

倒车轨迹尚无实车锚点，首轮必须有人手持PB5站在车旁。若第一段不是倒车左转、车辆突然前进、轮胎堵转或中间停顿不明显，立即按PB5；PB5无效则切断12 V。实车日志通过前，Mode120只算可烧录测试固件，不算比赛功能。
