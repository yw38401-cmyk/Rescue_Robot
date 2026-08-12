# PID调试UART4诊断协议

本协议只服务于`tests/motor_m3_m4_pid_tuning/`有人值守架空测试，不是正式比赛
协议，不得刷新正式通信看门狗，也不得迁入比赛固件冒充安全链路。

## 固定帧

- UART4：PC10 TX、PC11 RX，115200、8N1、3.3 V TTL。
- 固定16字节：`A5 5A D1 SEQ CMD 08 PAYLOAD[8] CRC_L CRC_H`。
- CRC-16/CCITT-FALSE覆盖字节0～13：多项式`0x1021`、初值`0xFFFF`、
  不反转、最终异或`0x0000`。
- 多字节整数使用小端序。
- 帧头、版本、长度、CRC、保留位或状态不合法时，命令不得生效。

## RDK到STM32命令

| CMD | 名称 | 8字节负载 |
| ---: | --- | --- |
| `0x72` | `SET_GAINS` | `int16 kp_x100, ki_x100, kd_x100, uint16 reserved=0` |
| `0x73` | `SET_TARGET` | `int16 average_target_x100, uint16 feedforward_pwm, int16 m3_left_target_x100, int16 m4_right_target_x100` |
| `0x74` | `ARM` | `uint32 0x50494431, uint32 reserved=0` |
| `0x75` | `START` | `uint32 0x50494431, uint32 reserved=0` |
| `0x76` | `STOP` | `uint16 reason, 6字节reserved=0` |

参数和目标只允许在`WAITING_START`状态改变。Kp/Ki范围为0～50，Kd为0～5，
每侧目标为0.01～20计数/10 ms，前馈PWM为0～320。左右目标同时为0时兼容旧脚本，
两侧都使用`average_target_x100`；否则两侧目标必须同时为合法正值。

`START`只有在合法`ARM`后的2秒窗口内有效。PB4/PB5保持低电平、PB3保持按下、
状态不允许或窗口过期都会拒绝启动。`STOP`始终可以触发锁止停车。

## STM32到RDK遥测

STM32发送ASCII单行，前缀为`PID`，其余字段均采用`key=value`：

```text
PID state=1 elapsed_ms=100 target_x100=400 m3_target_x100=440 m4_target_x100=360 kp_x100=600 ...
```

运行中每100 ms一行，停车时每500 ms一行，状态或PB3按下次数变化时立即发送。
速度、误差、目标和增益使用乘100整数，避免嵌入式浮点格式化依赖。

`last_result`：0成功、1坏帧、2状态不允许、3参数越界、4未ARM或已超时、
5重复命令、6不支持。
