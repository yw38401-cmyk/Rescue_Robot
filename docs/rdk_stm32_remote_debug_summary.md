# RDK X5—STM32 远程联调与烧录总结

> 历史说明：本文保留早期PING/PONG、烧录和台架联调证据。2026-08-24后的运行架构以`../rdk_control/README.md`和`protocol.md`为准：只有统一网关可以打开`/dev/ttyS1`，模式脚本不得直接占用UART4；本文中的直接串口命令只能在停止网关后的隔离诊断中使用。

> 整理日期：2026-07-31
>
> 适用范围：RDK X5、STM32F405RGT6、UART4、ST-Link、蜂鸣器及舵机台架测试。

## 1. 当前结论

目前已经打通两条独立链路：

1. **通信链路**：RDK X5 的 `/dev/ttyS1` 与 STM32 UART4 可以进行双向 PING/PONG。
2. **远程烧录链路**：Windows 通过 Wi-Fi/SSH 将 HEX 上传到 RDK，RDK 通过 USB 连接的 ST-Link 给 STM32 烧录。

远程烧录拓扑如下：

```text
Windows ──Wi-Fi/SSH──> RDK X5 ──USB──> ST-Link ──SWD──> STM32F405
```

这里的“无线烧录”是指 Windows 到 RDK 之间无线；RDK 到 ST-Link、ST-Link 到 STM32 仍然是有线连接。

当前 STM32 中最后烧录的是**舵机独立测试固件** `servo_test.hex`，它已经覆盖此前的 UART4/蜂鸣器诊断固件。舵机实物动作结果尚未反馈，不能将舵机功能标记为完成。

## 2. 已确认的硬件连接

### 2.1 RDK X5 与 STM32 UART4

| RDK X5 40Pin | 方向 | STM32F405 |
| --- | --- | --- |
| 物理 8 脚，UART1_TX | → | PC11，UART4_RX |
| 物理 10 脚，UART1_RX | ← | PC10，UART4_TX |
| 物理 6 脚，GND | ↔ | GND |

- RDK 设备节点：`/dev/ttyS1`
- 波特率：115200
- 格式：8N1
- 电平：3.3 V TTL
- 禁止交叉连接 3.3 V 或 5 V 电源，只连接 TX、RX、GND。

### 2.2 ST-Link 与 STM32

- 必需：SWDIO、SWCLK、GND、目标参考电压。
- 推荐：同时连接 NRST。
- ST-Link 的 USB 端插入 RDK X5，不能继续插在 Windows 电脑上。
- 已确认 RDK 能识别 ST-Link V2，OpenOCD 能读取约 3.215 V 目标电压并识别 STM32F405。

## 3. UART4 联调结果

测试目录：`tests/rdk_stm32_uart4_link/`

已完成：

- RDK UART1 本地回环：20/20 通过，成功率 100%。
- 回环 RTT：最小 25.70 ms、平均 28.95 ms、最大 29.94 ms。
- Python 协议测试：5 项全部通过。
- 可移植 C 协议测试通过。
- STM32 HAL 替身收发测试通过。
- RDK—STM32 实物 PING/PONG 已成功运行。
- 1000 次稳定性运行生成 `uart4_stability_1000.jsonl`，`wc -l` 显示 1000 行，用户提供的末尾记录均为 `PASS`。

注意：当前 12 字节 PING/PONG 帧只是诊断协议，不是正式比赛协议。根目录 `docs/protocol.md` 已建立固定 16 字节、CRC-16 的正式 V1 协议，但两端正式编解码和安全状态机尚未实现。

## 4. RDK 远程烧录环境

RDK 已安装：

```bash
openocd
usbutils
```

曾出现 `apt update` 提示软件源“not valid yet”，原因是 RDK 系统时间异常。可使用：

```bash
sudo timedatectl set-ntp true
sudo systemctl restart systemd-timesyncd
date
```

检查 ST-Link：

```bash
lsusb
openocd --version
```

## 5. 通用远程烧录流程

### 5.1 Windows 上传 HEX

命令必须在仓库根目录的 Windows PowerShell 中执行，不能在 RDK 的 SSH 终端中使用 Windows 路径。

```powershell
scp -O ".\路径\firmware.hex" sunrise@192.168.1.204:/home/sunrise/
```

这里使用 `-O` 强制传统 SCP 协议，以兼容当前 RDK SSH 环境。

如果出现 `Connection closed by 192.168.1.204 port 22`，先测试：

```powershell
ssh sunrise@192.168.1.204
```

如普通 SSH 也失败，在 RDK 本地终端执行：

```bash
sudo systemctl restart ssh
sudo systemctl status ssh --no-pager
sudo journalctl -u ssh -n 30 --no-pager
```

### 5.2 RDK 执行烧录

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/firmware.hex verify reset exit"
```

成功标志：

```text
** Programming Finished **
** Verified OK **
** Resetting Target **
```

`Unable to match requested speed ... using ...` 是 ST-Link 自动选择可用调试速度，只要最终出现 `Verified OK` 就不代表烧录失败。

## 6. 蜂鸣器测试固件

正式 CubeMX 工程已确认：

- 引脚：PA10
- 标签：`BUZZER`
- 模式：推挽 GPIO 输出
- 有效电平：高电平响
- 上电初始：低电平

新增模块：

- `stm32_firmware/Core/Inc/buzzer_test.h`
- `stm32_firmware/Core/Src/buzzer_test.c`

测试行为：初始化完成后拉高 PA10 约 300 ms，再由主循环非阻塞关闭；不使用 `HAL_Delay()`，错误处理会强制关闭蜂鸣器。

构建结果：Keil ARM Compiler 5.06 update 5，0 Error、0 Warning；Code 11026、RO-data 450、RW-data 56、ZI-data 2280 字节。

蜂鸣器实物是否响过尚未确认。该固件后来被舵机测试固件覆盖。

## 7. 当前舵机测试固件

推荐并已成功烧录的文件：

```text
saved_versions/servo_test_20260729_191033/
└─ stm32_firmware/MDK-ARM/servo_test.hex
```

默认配置：

- 信号输出：PC0
- 控制板接口：`JP307 / SERVO_4`
- PC1 始终保持低电平。
- 上电不输出舵机脉冲。
- 短按 PB3 后启用，初始脉宽 1500 us。
- PB4：切换到 1000 us。
- PB5：切换到 2000 us。
- PB4 与 PB5 同时按住：拉低输出并永久软件锁止，复位后恢复。

烧录命令：

```powershell
scp -O ".\saved_versions\servo_test_20260729_191033\stm32_firmware\MDK-ARM\servo_test.hex" sunrise@192.168.1.204:/home/sunrise/
```

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/servo_test.hex verify reset exit"
```

舵机必须使用匹配实物的独立 BEC/降压电源，并与 STM32 共地；禁止直接连接满电 3S 电池。首次动作必须拆除舵盘或机械连杆。

## 8. 恢复 UART4/蜂鸣器诊断固件

重新上传并烧录：

```powershell
scp -O ".\stm32_firmware\MDK-ARM\stm32_firmware\stm32_firmware.hex" sunrise@192.168.1.204:/home/sunrise/
```

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/stm32_firmware.hex verify reset exit"
```

当前正式工程仍临时使用已验证可启动的 16 MHz HSI；HSE/PLL 尚需单独完成硬件整改和实测。

## 9. PID 无线调参现状与下一步

现在可以通过“修改参数—重新编译—SCP 上传—OpenOCD 烧录”的方式无线迭代 PID，但每次都会复位 STM32，效率较低。

真正的在线调参还没有实现。建议下一步在正式 UART4 协议中增加：

- `SET_PID`：设置 Kp、Ki、Kd。
- `GET_PID`：读取当前值。
- `SAVE_PID`：经过人工确认后写入 Flash。
- 参数范围、数值有效性和输出限幅检查。
- 参数变化时清零积分项。
- CRC、帧长度、序号和回复确认。
- 通信失联、命令超时和 STOP 立即停车。
- 默认只修改 RAM，避免频繁或错误写入 Flash。
- 调试模式与比赛模式隔离。

速度 PID 上线前还必须确认轮径、编码器每圈计数、控制周期、电机最大安全 PWM、左右轮方向和速度单位。目前这些参数不能自行猜测。

## 10. 安全要求

1. 首次电机或 PID 测试必须架空车轮或使用滚轮台。
2. 电机动力电源和舵机 BEC 必须具有人工可立即切断的物理手段。
3. 烧录、复位、调试暂停或通信失联时，电机必须默认停车。
4. 舵机出现抖动、异响、堵转、电流突增或快速温升时，立即切断 BEC。
5. 不得把 PB4+PB5 软件锁止、复位键或 SSH 命令作为唯一急停措施。
6. 独立测试固件不包含完整比赛安全保护，不得用于无人值守或正式比赛运行。

## 11. 尚未完成

- 舵机 PC0/PC1 分别对应方框还是云台的最终线束映射。
- 舵机真实方向、中位、软限位、堵转电流和温升标定。
- 蜂鸣器实物发声确认。
- 正式 `docs/protocol.md` 对应的 RDK/STM32 双端实现与自动化测试。
- 左右轮速度闭环 PID 和在线调参协议。
- 通信看门狗、低电压、堵转、硬件看门狗和正式任务状态机的完整联调。
- HSE/PLL 正式时钟恢复与验证。
