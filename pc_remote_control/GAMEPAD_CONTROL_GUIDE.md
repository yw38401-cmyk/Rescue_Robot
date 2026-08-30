# RDK直连Xbox手柄遥控步骤

## 控制映射

- `RB`：死手键，必须持续按住才允许运动；松开立即停车。
- `LT`：前进线性油门，压下比例直接对应前进速度比例。
- `RT`：倒车线性油门，压下比例直接对应倒车速度比例。
- 左摇杆X：线性转向；左为正角速度，右为负角速度。
- `LB`：停车时按一次，在0～50%与50%～100%两个线性速度半区之间切换；行驶中按下不会切档。
- LT与RT同时压下：方向冲突，立即停车。
- 只推左摇杆：不动车，因为正式V1禁止原地旋转。

默认前进、倒车上限均为300 mm/s，转向上限60°/s。前进转向继续限制在线速度300 mm/s以内。只有完成架空验收后，才可在`/etc/rescue-robot/robot_modes.env`内逐级提高速度；不得直接跳到3000 mm/s。

## 第一次只读识别

先不要启动运动模式，在RDK执行：

```bash
sudo robot-mode stop
sudo /usr/bin/python3 /home/sunrise/rdk_control/run_mode.py gamepad \
  --diagnose --diagnose-seconds 20
```

依次操作左摇杆X、LT、RT、LB和RB。Xbox常见joydev输出应为：

```text
axis 0 = ...
axis 2 = ...
axis 5 = ...
button 4 = pressed/released
button 5 = pressed/released
```

如果没有`/dev/input/js0`，执行：

```bash
ls -l /dev/input
cat /proc/bus/input/devices
lsmod | grep '^joydev' || sudo modprobe joydev
```

现场接收器`3537:1098`需要动态绑定RDK内核自带的xpad。部署后的`sudo robot-mode gamepad`会先执行`rescue-xpad-bind.service`；可单独检查：

```bash
sudo systemctl restart rescue-xpad-bind.service
systemctl status rescue-xpad-bind.service --no-pager -l
ls -l /dev/input/js0
```

实际编号不同时，在`/etc/rescue-robot/robot_modes.env`覆盖：

```text
RESCUE_GAMEPAD_DEVICE=/dev/input/js0
RESCUE_GAMEPAD_STEERING_AXIS=0
RESCUE_GAMEPAD_LEFT_TRIGGER_AXIS=2
RESCUE_GAMEPAD_RIGHT_TRIGGER_AXIS=5
RESCUE_GAMEPAD_SPEED_TOGGLE_BUTTON=4
RESCUE_GAMEPAD_DEADMAN_BUTTON=5
RESCUE_GAMEPAD_FORWARD_MAX_MM_S=300
RESCUE_GAMEPAD_REVERSE_MAX_MM_S=300
RESCUE_GAMEPAD_ANGULAR_MAX_DDEG_S=600
RESCUE_GAMEPAD_DEADZONE=0.15
```

## 启动与架空验收

```bash
sudo systemctl daemon-reload
sudo systemctl restart robot-gateway.service
sudo robot-mode gamepad
systemctl status robot-gateway.service robot-mode@gamepad.service --no-pager -l
fuser -v /dev/ttyS1
journalctl -u robot-gateway.service -u robot-mode@gamepad.service -f
```

必须先架空四轮，并确认`state=5,link=1,lfault=0`、静止时四路PWM均为0。启动后先完全松开RB、LT和RT一次完成安全解锁，然后：

1. 默认低半区下按住RB，缓慢压LT，确认完整行程只覆盖0～50%前进速度且呈线性；松LT停车。
2. 停车时按一次LB切到高半区，再压LT，确认覆盖50%～100%；完全松开LT仍必须停车。再停车按一次LB切回低半区。
3. 低半区按住RB缓慢压RT，确认倒车方向与线性油门；松RT停车。
4. 低油门下分别向左、右推左摇杆，确认车体转向方向。
5. 同时压LT和RT，必须保持四路PWM0。
6. 保持少量油门时松开RB，必须立即停车。
7. 再次低速运动时拔掉手柄，模式必须退出且四路PWM回0。

在架空测试、松RB停车、拔线停车和方向确认全部通过前，不得落地测试。

## 安全停止

- 普通停车：松开LT、RT或RB，然后执行`sudo robot-mode stop`。
- 服务异常：`sudo systemctl stop robot-mode@gamepad.service`，并确认最新SPD4四路PWM0。
- 方向错误、异响、堵转、过流或软件停车无效：立即切断整车总电源。
- 当前手柄程序不映射软件急停组合键，避免误触；需要锁存急停时使用电脑UI红色按钮，现场异常优先切断总电源。
