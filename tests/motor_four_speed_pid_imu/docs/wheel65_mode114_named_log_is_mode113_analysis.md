# 名为Mode114的取回日志实际仍为Mode113

取回文件`wheel65_mode114_imu_circle_mode112_180s_ground_1.log`的文件名不代表实际固件。其SPD4全部显示`mode=113,phase=340,target=2000,tl=600,tr=3400,yrt=22918`，PWM最大240，证明STM32仍运行旧Mode113。

本轮在17.4 s进入`state=5`，最终四PWM为0。该结果只是Mode113第二次堵转证据，不是Mode114半径验证。

重测前必须同时满足：RDK上HEX SHA-256为`A56DBA711012B180A6363B593468482C4FD1D655B88AFC9D2D47FE71FBA76422`；OpenOCD显示`Verified OK`；车辆静止遥测先显示`mode=114`。任一项不符都不允许落地起步。
