# 电脑遥控使用与恢复指南

本目录提供Windows遥控UI、RDK TCP-UART桥和systemd常驻服务。它复用
独立Mode72调试固件，不属于正式比赛自主运行固件。

> 安全要求：首次烧录或更换固件后必须有人值守，确认零速和停车正常后
> 再落地测试。不得删除通信看门狗、IMU故障、堵转或急停保护。

## 1. 启动UI

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "G:\rescue robot\pc_remote_control\start_ui.ps1"
```

输入RDK服务中配置的遥控口令。它不是SSH密码，至少需要8个字符，不应
写入仓库。连接成功响1声，自动校准并进入可控状态后响2声；无需PB3。

如果RDK地址变化：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "G:\rescue robot\pc_remote_control\start_ui.ps1" -RobotHost "<RDK_IP>"
```

端口默认是`8765`。也可以在UI断开后直接修改顶部IP再连接。

## 2. WASD

| 按键 | 动作 |
|---|---|
| `W` | 前进 |
| `S` | 受限倒车 |
| `W+A` / `W+D` | 前进左转 / 右转 |
| `S+A` / `S+D` | 倒车左转 / 右转 |

不需要空格；松开全部按键或窗口失焦即普通停车。原地旋转未开放。
前进和倒车间建议先松键0.3～0.5秒，减少机械冲击。

只有`state=2`时才允许操作。`state=4`是通信/命令超时，`state=5～8`
分别是M1～M4堵转锁止；排除原因并复位前不能继续运动。

## 3. RDK常驻服务

把`rdk/pc_remote_bridge.py`部署到RDK，并将
`rdk/pc-remote-bridge.service`安装到`/etc/systemd/system/`。在仅root
可读的`/etc/rescue-robot/pc_remote_bridge.env`中设置：

```text
RESCUE_REMOTE_TOKEN=<至少8字符的独立遥控口令>
```

启用并检查服务：

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now pc-remote-bridge.service
systemctl status pc-remote-bridge.service --no-pager
```

正常状态为`active (running)`。遥测日志默认位于：

```text
/home/sunrise/pc_remote_bridge.log
```

## 4. 测试其他程序后重新烧录遥控版

本仓库不提交Keil生成的HEX。先用以下工程重新构建Mode72：

```text
tests/motor_four_speed_pid_imu/stm32_firmware/MDK-ARM/motor_rdk_v1_active_mode72.uvprojx
```

生成文件：

```text
tests/motor_four_speed_pid_imu/stm32_firmware/MDK-ARM/stm32_firmware/motor_rdk_v1_active_mode72.hex
```

上传到RDK，其中`<PC_LAN_IP>`必须是电脑与RDK同网段的物理网卡地址：

```powershell
scp -o BindAddress=<PC_LAN_IP> "G:\rescue robot\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_rdk_v1_active_mode72.hex" sunrise@<RDK_IP>:/home/sunrise/motor_rdk_v1_active_mode72.hex
ssh -b <PC_LAN_IP> sunrise@<RDK_IP>
```

在RDK上停止所有UART4测试服务：

```bash
sudo systemctl stop pc-remote-bridge.service
sudo systemctl disable --now mode73_offline_4m.service
sudo systemctl disable --now mode74_single_side_left30.service
sudo systemctl disable --now mode75_button_straight_turn.service
sudo systemctl disable --now mode76_reverse_left90.service
```

核对本地与远端`sha256sum`一致后烧录：

```bash
sudo openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program /home/sunrise/motor_rdk_v1_active_mode72.hex verify reset exit"
```

必须看到`Programming Finished`、`Verified OK`和`Resetting Target`。随后：

```bash
sudo systemctl enable --now pc-remote-bridge.service
systemctl show pc-remote-bridge.service -p ActiveState -p SubState -p MainPID -p NRestarts
```

重新打开UI，等待两声并确认以下零速遥测后再按WASD：

```text
state=2
vreq=0
wreq=0
p1=0,p2=0,p3=0,p4=0
lfault=0
```

## 5. 安全停止

普通情况先松开全部按键。异常时点击UI红色急停；若仍未停车，立即切断
小车总电源。急停、通信、IMU或堵转锁止后，必须排除原因并复位STM32，
不能用WASD强行恢复。
