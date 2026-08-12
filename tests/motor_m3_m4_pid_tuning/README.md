# M3/M4 双轮 PID 架空调试工程

本目录是与正式 `stm32_firmware/` 隔离的独立 Keil 测试工程，用于逐步调试
M3 左轮和 M4 右轮的速度闭环。它不是比赛固件，禁止直接用于无人值守或落地
运行。

## 第一版调试边界

- M3 左轮：PC8/PC9 双边沿 EXTI 软件正交解码。
- M4 右轮：PA8/PA9、TIM1 硬件编码器模式。
- M3 使用已验证候选前进方向 B，M4 使用方向 A。
- 控制周期为 10 ms。
- 轮径、轮距和每圈计数尚未冻结，因此当前速度单位是“每 10 ms 编码器计数”，
  不冒充 mm/s。
- PB3 稳定按下 30 ms 后启动一次 5 秒测试；运行中再次按 PB3会锁止停车。
- PB4/PB5 任一路原始低电平立即锁止停车。
- 任一路编码器连续 500 ms 没有变化时进入 `STALL_FAULT`。
- PWM 硬上限为 `320/1049`，约 30.5%；5 秒到时强制停车且不能再次启动。
- 上电、初始化失败、错误处理和所有终止状态都会清零两路 PWM、方向输出和
  PID 积分项。

## 当前首轮参数

参数位于 `stm32_firmware/Core/Inc/motor_pid_tuning.h`：

| 参数 | 当前测试值 | 含义 |
| --- | ---: | --- |
| 目标 | 4.0 计数/10 ms | 根据既往 PWM160 架空记录保守选取，仅用于首轮 |
| 前馈 PWM | 160 | 已能让两轮架空起转的历史实测值 |
| Kp | 6.0 | 首轮只打开 P 项 |
| Ki | 0.0 | 取得 P 环数据前保持关闭 |
| Kd | 0.0 | 取得 P 环数据前保持关闭 |
| PWM 上限 | 320 | 防止首轮调节直接进入高功率区 |

这些都不是比赛参数。每次只能改变一类参数，修改后必须重新运行主机测试和
Keil构建，并把实车结果写入测试记录。

## PB3蜂鸣与按键诊断

- PB3稳定拉低30 ms后，PA10有源蜂鸣器高电平响300 ms。
- `g_pb3_buzzer_press_count`每识别到一次新按下沿就增加1。
- UART4遥测同时上报`key_start`、`key_red`、`key_blue`、`buzzer`和
  `press_count`。
- 如果按PB3时`key_start`始终为0，说明当前按钮没有拉低PB3，应先修复接线；
  此前项目中曾出现“启动按钮实际接到PB5”的情况。

蜂鸣器只证明PB3按下沿已被识别，不代表电机启动条件和动力接线一定正常。

## UART4远程调试

本测试工程使用独立的16字节PID诊断命令帧，版本为`0xD1`，CRC采用
CRC-16/CCITT-FALSE。它不是根目录正式比赛V1协议，禁止与旧12字节PING/PONG
在同一个UART会话中混用。详细字段见[REMOTE_PROTOCOL.md](REMOTE_PROTOCOL.md)。

支持100 ms运行遥测、在线设置PID和目标、两步骤远程启动以及远程STOP。参数
只允许在`WAITING_START`状态修改；远程启动必须先发送`ARM`，并在2秒内发送
`START`。`STOP`无需ARM，任何状态都优先停车。

`--left-target`对应M3左轮，`--right-target`对应M4右轮；两项必须同时提供。
未提供时两侧继续使用公共`--target`，保持旧命令兼容。

上传RDK脚本：

```powershell
scp -O ".\tests\motor_m3_m4_pid_tuning\rdk\pid_tuner.py" `
  sunrise@192.168.1.204:/home/sunrise/
```

只监视PB3、蜂鸣器和PID遥测：

```bash
python3 -m pip install --user pyserial
python3 /home/sunrise/pid_tuner.py \
  --port /dev/ttyS1 \
  --output /home/sunrise/pid_telemetry.csv
```

在线设置参数并执行一次远程架空测试：

```bash
python3 /home/sunrise/pid_tuner.py \
  --port /dev/ttyS1 \
  --kp 6.0 --ki 0.0 --kd 0.0 \
  --target 4.0 --feedforward 160 \
  --start \
  --i-understand-wheels-must-be-lifted \
  --duration 10 \
  --output /home/sunrise/pid_kp6.csv
```

左右差速直线修正示例：

```bash
python3 /home/sunrise/pid_tuner.py \
  --port /dev/ttyS1 \
  --kp 6.0 --ki 4.0 --kd 0.0 \
  --target 4.0 --left-target 4.4 --right-target 3.6 --feedforward 90 \
  --start --i-understand-wheels-must-be-lifted \
  --duration 6 --output /home/sunrise/pid_ground_trim_44_36.csv
```

运行中在该脚本终端按`Ctrl+C`，脚本会尝试先发送STOP。不得另开第二个程序
同时占用`/dev/ttyS1`。软件STOP仍不能替代物理断电。

串口未被其他程序占用时，可单独发送STOP：

```bash
python3 /home/sunrise/pid_tuner.py --port /dev/ttyS1 --stop --duration 2
```

## 数据记录

固件除UART4实时输出外，也在 RAM 中保存最多 500 个样本：

```text
g_motor_pid_log[0..g_motor_pid_log_count-1]
```

每个样本包含时间、两侧速度（`speed_x100 / 100` 得到计数/10 ms）和两侧 PWM。
必须等电机自动停车并切断动力电源后，才可暂停调试器或导出数组。电机运行时
禁止命中断点或单步，否则软件限时和停转保护也会暂停。

## 构建与主机测试

Keil 工程：

```text
stm32_firmware/MDK-ARM/stm32_firmware.uvprojx
```

主机测试：

```powershell
powershell -ExecutionPolicy Bypass -File tests/motor_m3_m4_pid_tuning/tests/run_host_test.ps1
```

工程复用仓库正式 `stm32_firmware/Drivers`，没有复制 HAL/CMSIS。当前继续使用
已在单模块测试中能启动的 16 MHz HSI；正式 HSE/PLL 问题仍需单独整改。

## 首轮实车步骤

1. 检查 M4 动力插头的端子锁片、压接和抗振固定；此前曾发生接触不良。
2. 断开电机动力和舵机 BEC，烧录本工程；复位后确认 TIM3 CH1/CH4 为 0，
   四个方向 GPIO 为低。
3. 两只驱动轮可靠架空，人员守在物理断电开关旁，再接通带限流的 3S 电源。
4. 短按 PB3，只运行首轮 5 秒 P 环测试；确认两轮方向相对车头确实为前进。
5. 运行期间不暂停 CPU。出现单轮停转、异响、剧烈振动或明显加速时立即物理
   断电。
6. 自动停车后先断开电机动力，再读取 `g_motor_pid_state`、日志数组、编码器
   无效跳变数、电池电压、电流及温升。
7. 根据曲线先调整 Kp；P 环稳定后才增加很小的 Ki，最后仅在确有必要时尝试
   Kd。每次修改只进行一轮架空测试。

## 异常停止

出现失控、方向错误、堵转、异响、过流、冒烟、接头发热或快速温升时，立即
物理切断电机动力电源或整车总电源。PB3/PB4/PB5、复位、SSH 和调试器暂停
都不能作为唯一急停手段。
