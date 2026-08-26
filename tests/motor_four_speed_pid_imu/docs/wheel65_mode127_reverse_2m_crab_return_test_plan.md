# Mode127倒车2 m侧滑补偿与末端回正测试

## 参数

- mode/phase：127/127
- 距离目标：9956 counts，标称倒车2 m
- 巡航目标：30 counts/20 ms；PWM上限240；最低轮速目标6 counts/20 ms
- 前段蟹行目标：左`+2.50°`
- 距终点3000 counts起按剩余距离线性回到0°
- 末端同步缩小航向差速权限，禁止任一侧低于6 counts/20 ms
- HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_reverse_distance_2m_crab_return_65mm_remote.hex`
- SHA-256：`3C2770C5961BBE463535177610B20304038E436C8F6DFF42C5BB9B38979C85DF`

## 验收记录

同一固定点记录纵向距离；终点从车后观察并分别测车前、车后相对原中心线的横移，注明左/右。若车前与车后相差不超过1 cm且都接近0，说明末端基本平行；两者差距明显则根据日志实际最终`arel`调整回正起点或权限。

正常完成必须为`state=3,phase=127`、`dprog`达到9956附近且四PWM为0。若出现错误方向、快速出线、堵转或异响，立即PB5；监视端Ctrl+C也会发送急停，必要时切断12 V电机电源。
