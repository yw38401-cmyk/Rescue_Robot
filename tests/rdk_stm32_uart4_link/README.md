# RDK X5 与 STM32F405 UART4 链路测试

本目录用于验证以下最小通信链路：

```text
RDK X5 UART1（40Pin） <-> STM32F405 UART4（PC10/PC11）
```

它只验证串口电气连接、双向收发、固定帧校验、序号对应和连续通信稳定性，
不包含视觉、运动指令、电机 PWM、舵机或比赛任务逻辑。

## 与正式工程的边界

- 当前正式 STM32 工程仍在 `stm32_firmware/`。
- 正式工程当前持续把两路电机 PWM 和方向输出保持为零。
- 根目录正式 `docs/protocol.md` 尚未建立。
- 本目录使用的 `PING/PONG` 是诊断协议，不是正式比赛通信协议。
- `stm32/` 中的代码已在本次有人值守实验中临时加入正式 Keil 工程，
  接入方式记录在 `stm32/INTEGRATION.md`。
- `main.c` 本次测试使用已在实板验证能启动的 16 MHz HSI，并调用诊断任务；
  测试结束后应移除诊断接入并单独整改正式 HSE/PLL。
- 测试结束后不得把诊断命令直接当作正式运动协议继续使用。

## 已确认的接口参数

| 设备 | 发送 | 接收 | 参数 |
| --- | --- | --- | --- |
| RDK X5 | 40Pin 物理 8 脚 | 40Pin 物理 10 脚 | UART1，`/dev/ttyS1`，3.3 V |
| STM32F405 | PC10 | PC11 | UART4，115200，8N1 |

如果使用 RDK X5 Module 载板，必须先确认 40Pin IO 电平选择在 3.3 V，
不得在 1.8 V 档直接进行本测试。

## 接线

两块板全部断电后再接线：

| RDK X5 | STM32F405 |
| --- | --- |
| 物理 8 脚，UART1_TX | PC11，UART4_RX |
| 物理 10 脚，UART1_RX | PC10，UART4_TX |
| 任一 GND | GND |

要求：

- TX 必须交叉连接到对方 RX。
- 只连接 TX、RX、GND，不连接两块板的 3.3 V 或 5 V 电源脚。
- 首次测试断开电机动力电源、舵机 BEC 和执行机构电源。
- STM32 只保留逻辑供电，RDK 使用自己的合规电源。
- 有示波器或逻辑分析仪时，先确认双方 TX 空闲电平接近 3.3 V。

## 测试帧

每帧固定 12 字节：

| 位置 | 含义 |
| --- | --- |
| 0～1 | 帧头 `0xA5 0x5A` |
| 2 | 8 位循环序号 |
| 3 | 命令：`0x70` PING，`0x71` PONG |
| 4～10 | 7 字节诊断负载；PONG 原样回显 |
| 11 | 字节 0～10 的 CRC-8 |

CRC-8 参数为多项式 `0x07`、初值 `0x00`、不反转、最终异或
`0x00`。该结构参考了仓库历史协议快照，但命令值专用于本测试。

## 第一步：RDK 本地回环

1. 关闭 RDK。
2. 暂时短接 40Pin 物理 8 脚和 10 脚。
3. 启动 RDK 并通过 SSH 登录。
4. 安装 Python 串口库：

   ```bash
   python3 -m pip install --user pyserial
   ```

5. 把本目录复制到 RDK 后执行：

   ```bash
   cd tests/rdk_stm32_uart4_link
   python3 rdk/rdk_uart_link_test.py \
     --mode loopback \
     --port /dev/ttyS1 \
     --baud 115200 \
     --count 20
   ```

20 帧全部成功，才能进入下一步。完成后关闭 RDK并移除 TX/RX 短接线。

RDK 官方镜像通常也带有回环示例，可交叉验证：

```bash
sudo python3 /app/40pin_samples/test_serial.py
```

选择 `/dev/ttyS1` 和 `115200`。

## 第二步：连接 STM32

1. 按本文件“接线”表交叉连接并再次复核。
2. 使用 Keil 打开 `stm32_firmware/MDK-ARM/stm32_firmware.uvprojx`，
   烧录已经构建的诊断固件。
3. 保持电机主电源和舵机电源断开，烧录后复位 STM32。
4. 在 RDK 执行：

   ```bash
   python3 rdk/rdk_uart_link_test.py \
     --mode peer \
     --port /dev/ttyS1 \
     --baud 115200 \
     --count 100 \
     --interval 0.1 \
     --timeout 0.5 \
     --output uart4_result.jsonl
   ```

正常输出示例：

```text
seq=000 status=PASS rtt_ms=2.14
seq=001 status=PASS rtt_ms=1.87
...
summary sent=100 passed=100 failed=0 success_rate=100.00%
```

## 验收标准

- RDK 本地回环连续 20 帧全部通过。
- RDK 与 STM32 连续 100 帧全部通过。
- PONG 的序号和 7 字节负载与对应 PING 完全一致。
- CRC 错误、错误命令和超时不会被计为成功。
- STM32 的接收溢出、UART 错误和回复丢弃计数均为 0。
- 测试全程 TIM3 两路 PWM 为 0，四个电机方向输出为低。
- 拔掉任一 TX/RX 线后，RDK 在设定超时内报告失败，不得假报成功。
- 实测结果填写到 `TEST_RECORD_TEMPLATE.md`，确认后再同步到
  `docs/test_record.md`。

## STM32 可观察变量

通过 Keil Watch 可观察：

- `g_uart_link_test_valid_ping_count`
- `g_uart_link_test_crc_or_frame_error_count`
- `g_uart_link_test_rx_overflow_count`
- `g_uart_link_test_uart_error_count`
- `g_uart_link_test_tx_drop_count`

调试器暂停 CPU 时串口接收和软件安全逻辑都会停止，因此只允许在电机动力
断开的条件下观察。

## 本机静态检查

在 Windows 仓库根目录执行：

```powershell
powershell -ExecutionPolicy Bypass `
  -File tests/rdk_stm32_uart4_link/run_host_checks.ps1
```

该命令检查 Python 帧实现，并使用 GCC 严格编译、运行可移植 C 协议测试。
它不等价于 Keil 构建，也不能代替真实硬件联调。

当前诊断固件已使用 ARM Compiler 5.06 update 5（build 528）完成 Keil
Build：0 Error、0 Warning，程序大小 Code 10906、RO-data 450、
RW-data 48、ZI-data 2280 字节。生成的 HEX 位于
`stm32_firmware/MDK-ARM/stm32_firmware/stm32_firmware.hex`。

## 异常时安全停止

出现接线发热、接口电压异常、STM32 复位循环、串口持续错误或任何执行机构
动作时，立即断开电机动力电源和舵机电源；必要时断开整车总电源。重新上电前
确认 TX/RX 未接反、两板共地、IO 均为 3.3 V，并确认正式电机输出仍为零。
