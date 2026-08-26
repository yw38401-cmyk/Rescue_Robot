# Mode121 倒车60 cm半径左右90°组合验证

## 参数与动作

Mode121沿用Mode120已经通过的倒车左90°—全停800 ms—倒车右90°自动序列，只把`SPEED_PID_PIVOT_INNER_RATIO`从0.075提高到0.322。该值来自Mode120首轮40.125 cm保守锚点对60 cm目标的计算结果；倒车左/右预测为0.3221/0.3215，本轮统一取0.322，避免在只有一轮滑移样本时制造虚假方向精度。

FF0.70、60°/s、外轮目标、PWM1049、90°越线停车及所有安全保护保持不变。因半径扩大、轮程增加，总硬超时由10秒放宽到12秒。

## 构建证据

- 工程：`stm32_firmware/MDK-ARM/motor_reverse_left90_pause_reverse_right90_r60_ff070_65mm_remote.uvprojx`
- HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_reverse_left90_pause_reverse_right90_r60_ff070_65mm_remote.hex`
- HEX大小：85686 bytes
- SHA-256：`E68B5E2E3B51D5640AACEFB69314B3801086659A5BBFF2DC3A5F394DE4D6A286`
- Keil ARMCC5：0 Error、0 Warning；Code 28628、RO-data 1780、RW-data 500、ZI-data 4412。
- 半径计算器6项测试通过；Mode120同一控制路径的完整主机回归此前已通过。

## 实车验收

从同一车体参考点记录最终向后/向前和向左/向右位移，固定机位视频应覆盖第一段结束时的800 ms停车位置。目标是验证半径是否由约40 cm增加到约60 cm，而不是要求首轮厘米级精准。

正常结束必须为`state=3`、四PWM0，且`lfault/blow/i2c/gap/drop/uerr`全0。第一段方向错误、半径反而明显缩小、中间未全停、轮胎堵转或轨迹即将越界时按PB5；无效则切断12 V。
