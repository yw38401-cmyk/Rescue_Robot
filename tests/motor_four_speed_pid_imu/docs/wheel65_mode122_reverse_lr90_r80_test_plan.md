# Mode122 倒车80 cm半径左右90°组合验证

Mode122沿用Mode120/121已经通过的倒车左90°—全停800 ms—倒车右90°自动序列，仅将`SPEED_PID_PIVOT_INNER_RATIO`设为0.460，对应计算器的倒车左/右80 cm候选0.4606/0.4594。FF0.70、60°/s、PWM1049、90°越线停车和全部安全保护不变；总硬超时放宽至14秒。

## 构建证据

- 工程：`stm32_firmware/MDK-ARM/motor_reverse_left90_pause_reverse_right90_r80_ff070_65mm_remote.uvprojx`
- HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_reverse_left90_pause_reverse_right90_r80_ff070_65mm_remote.hex`
- HEX大小：85686 bytes
- SHA-256：`AE388454B2D41E2BF7DE22D3F8F3D57BD8DFF82FAB5218F97FE58965D99FE02B`
- Keil ARMCC5：0 Error、0 Warning；Code 28628、RO-data 1780、RW-data 500、ZI-data 4412。
- 半径计算器6项测试通过；控制代码未改变，继续使用Mode120已完成完整主机回归的同一路径。

实车在后方和右侧各预留至少2.2 m。记录最终纵向/横向位移；正常结束必须为`state=3`、四PWM0且全部诊断为0。方向错误、轨迹越界、堵转或停顿期间仍有PWM时按PB5，无效则切断12 V。
