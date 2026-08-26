# RDK统一控制网关与模式脚本

## 65 mm轮转弯半径参数计算

离线工具`turn_radius_parameter_calculator.py`使用Mode118/119前进左右90°实测锚点，为其他目标中心半径计算`SPEED_PID_PIVOT_INNER_RATIO`初值。例如`python3 turn_radius_parameter_calculator.py 60 --direction both`。输出只用于下一轮有人值守标定；当前可靠小半径约42 cm，倒车尚无65 mm实测锚点，不能直接套用。模型依据和限制见`../tests/motor_four_speed_pid_imu/docs/wheel65_turn_radius_parameter_model.md`。

本目录实现固定架构：STM32只保存硬件标定、基础运动执行器和安全保护；RDK负责遥控、自主任务、标定流程和模式切换。以后新增调车模式时，不再创建直接打开`/dev/ttyS1`的新脚本或新STM32预处理宏固件。

```text
Windows UI / RDK autonomous / calibration mode
                    ↓ semantic JSON over Unix socket
robot_gateway.py（唯一UART4所有者）
                    ↓ UART4 V1, CRC, 20 Hz motion, 10 Hz heartbeat
STM32统一执行固件
                    ↓ local PI/yaw/distance/servo limits/watchdogs
motors and servos
```

65 mm正式版本的前馈、PI、S曲线、距离、转向和安全限值只保存在STM32；
网关与模式只发送语义目标。遥控上限为前进3000 mm/s、倒车300 mm/s；
前进0～300为普通区，300以上由STM32逐步开放到PWM1049，
W/S+A/D固定发送实测60°/s滚动转向语义目标，由STM32使用Mode116/117/120冻结参数执行；禁止继续使用历史`700`哨兵触发裸PWM。网关会自动回应
`TEAM_SELECTED`和`START_REQUEST`供比赛自主模式使用。电脑`remote`模式由网关直接在周期心跳中声明，STM32自动进入遥控运行态，不存在第二层遥控许可，也不读取PB3/PB4/PB5；UI断开、模式退出或心跳超时立即停车。UI口令仅用于拒绝无关电脑的控制命令。

## 不可破坏的边界

- 只有`robot_gateway.py`可以打开`/dev/ttyS1`。
- 模式脚本不得发送原始PWM、方向GPIO或舵机脉宽。
- STM32继续负责四轮闭环、PWM/速度/积分限幅、通信与运动看门狗、堵转、IMU、低压和最终停车；PB5是蓝方按钮，不是正式急停键。
- 同一时刻只有一个模式持有控制租约；第二个模式会被拒绝。
- 模式退出或切换时，网关立即改为零速度并关闭两路舵机脉冲。
- UI按20 ms周期发送保持命令，全部松键即发零速；模式脚本卡住且150 ms没有刷新运动命令时，网关也先改为零速度。remote模式的STM32运动帧500 ms或心跳400 ms超时同样只死手停车，不永久锁止。自主模式仍保持严格的200/400 ms故障锁止。

## 目录

| 文件 | 用途 |
|---|---|
| `robot_gateway.py` | 唯一UART4所有者、V1打包、租约、超时和遥测分发 |
| `gateway_client.py` | 所有模式使用的语义命令客户端 |
| `modes/remote_control.py` | Windows UI遥控及底盘/舵机隔离调试入口，监听TCP 8765 |
| `modes/autonomous.py` | 有界自主动作运行器；视觉比赛策略未完成 |
| `modes/wheel_encoder_calibration.py` | 65 mm轮逐轮手转10圈计数；只读SPD4且要求四路PWM为0 |
| `modes/wheel_rolling_calibration.py` | 65 mm轮落地零PWM直线手推距离，采集四轮counts/mm |
| `modes/yaw_feedforward_sweep.py` | Mode115专用：确认安全待机后授权45秒三段角速度前馈扫描并自动汇总 |
| `run_mode.py` | systemd模式入口 |
| `robot-mode` | `remote/autonomous/chassis-test/servo-test/stop/status`切换命令 |
| `systemd/` | 网关和模式服务 |
| `missions/autonomous.json` | 当前默认禁用的自主任务文件 |

## 模式切换

部署后在RDK执行：

```bash
sudo robot-mode remote
sudo robot-mode autonomous
sudo robot-mode chassis-test
sudo robot-mode servo-test
sudo robot-mode stop
sudo robot-mode status
```

`robot-mode`会先停止旧模式；旧模式的Unix Socket断开会触发网关零速与双舵机关闭，然后再启动新模式。模式编号不会发送给STM32，STM32只识别基础动作。

- `remote`：电脑UI可调底盘与舵机，但仍受零速互锁。
- `chassis-test`：同一UI只允许底盘命令，拒绝舵机命令。
- `servo-test`：同一UI只允许舵机命令，任何非零底盘命令都会被拒绝。
- `autonomous`：运行RDK自主策略；当前默认任务文件禁用。

以后增加直线标定、转向标定、视觉跟随等模式，只增加新的RDK模式客户端并复用`GatewayClient`，不得再增加独占UART的服务或为模式复制一套STM32固件。

65 mm轮换装后的第一项测试不驱动电机。先停止当前模式，再直接运行`modes/wheel_encoder_calibration.py`获取临时互斥租约；脚本只读取SPD4，网关继续发送零速度。它在每次采样时强制检查`link=1`、`lfault=0`、`vreq=wreq=0`和四路PWM0，任一条件不满足立即拒绝记录。该脚本不改变STM32轮径、距离、前馈或转向参数。

## 模式到网关的语义命令

当前网关接受：

- `command`：线速度、角速度和deadman；
- `distance`：动作编号、距离和最大速度；
- `actuator`：方框/云台角度和最大速率；
- `cancel`：取消当前动作并发零速度；
- `estop`：发送V1紧急停止并锁存；
- `ping`：模式健康检查，不替代运动刷新。

转角动作、正式动作完成事件、在线参数暂存/提交尚未加入统一协议；在协议和STM32执行器完成前，不能用计时角速度冒充精确转角接口。

## 自主模式现状

`missions/autonomous.json`故意设置为`enabled=false`。当前已有物资识别、深度和中心范围对准，但目标到运动的正式闭环、场地感知和完整比赛任务状态机尚未完成；直接运行自主模式会安全拒绝，而不会让机器人盲动。

完成感知后，自主策略应通过`GatewayClient`发送同一组基础动作。示例任务文件可以包含`stop`、有界`velocity`、单次`distance`和`actuator`动作，但计时动作只用于有人值守台架，不作为比赛路径定位。

## RDK部署

```bash
sudo systemctl disable --now pc-remote-bridge.service
sudo systemctl disable --now mode73_offline_4m.service
sudo systemctl disable --now mode74_single_side_left30.service
sudo systemctl disable --now mode75_button_straight_turn.service
sudo systemctl disable --now mode76_reverse_left90.service

sudo install -d -o sunrise -g sunrise /home/sunrise/rdk_control
sudo cp -a /home/sunrise/rdk_control_upload/. /home/sunrise/rdk_control/
sudo install -m 0644 /home/sunrise/rdk_control/systemd/robot-gateway.service /etc/systemd/system/
sudo install -m 0644 /home/sunrise/rdk_control/systemd/robot-mode@.service /etc/systemd/system/
sudo install -m 0755 /home/sunrise/rdk_control/robot-mode /usr/local/sbin/robot-mode

sudo install -d -m 0750 /etc/rescue-robot
sudo systemctl daemon-reload
sudo systemctl enable --now robot-gateway.service
```

`/etc/rescue-robot/robot_modes.env`至少配置：

```text
RESCUE_REMOTE_TOKEN=<至少8字符的独立遥控口令>
RESCUE_AUTONOMOUS_MISSION=/home/sunrise/rdk_control/missions/autonomous.json
```

## 验证

```bash
python3 -m py_compile /home/sunrise/rdk_control/*.py /home/sunrise/rdk_control/modes/*.py
systemctl show robot-gateway.service -p ActiveState -p SubState -p MainPID -p NRestarts
fuser /dev/ttyS1
sudo robot-mode remote
tail -f /home/sunrise/robot_gateway.log
```

`fuser /dev/ttyS1`只能显示`robot_gateway.py`对应的一个进程。正式握手完成前必须保持四路PWM为0；只有STM32 `state=5`、`lfault=0`且电池已标定，才允许架空低速测试。

## 故障恢复

- 普通切换：`sudo robot-mode stop`。
- 软件急停后：排除原因，复位STM32，并执行`sudo systemctl restart robot-gateway.service`生成新的网关会话，再重新选择模式。
- UART被其他进程占用：停止旧Mode73～76及旧桥服务，确认`fuser /dev/ttyS1`后再启动网关。
- 任何失控、异响、舵机堵转、过流或异常温升：能正常通信时立即点击UI“紧急停止”；若车体仍有动作、通信状态不明或软件急停无效，立即切断整车总电源。PB5是蓝方选择按钮，不是急停键。
