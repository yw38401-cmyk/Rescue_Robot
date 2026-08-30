# RDK统一控制网关与模式脚本

## 65 mm轮转弯半径参数计算

离线工具`turn_radius_parameter_calculator.py`使用Mode118/119前进左右90°实测锚点，为其他目标中心半径计算`SPEED_PID_PIVOT_INNER_RATIO`初值。例如`python3 turn_radius_parameter_calculator.py 60 --direction both`。当前前进左/右最小可靠锚点半径为42.255/42.085 cm，倒车Mode120～122已有40.125/57.750/85.800 cm三个分段锚点；低于各自最小锚点时下位机钳位而不继续外推。模型依据和限制见`../tests/motor_four_speed_pid_imu/docs/wheel65_turn_radius_parameter_model.md`和`../docs/chassis_65mm_frozen_parameters.md`。

本目录实现固定架构：STM32只保存硬件标定、基础运动执行器和安全保护；RDK负责遥控、自主任务、标定流程和模式切换。正式控制链路为USBC500 USB CDC（默认`/dev/ttyACM0`），UART4仅作回退。以后新增调车模式时，不再创建直接打开控制设备的新脚本或新STM32预处理宏固件。

## 减速带 IMU 影响测试

`modes/imu_bump_test.py`用于验证“上电静止校准后通过减速带”是否改变板载
LSM6DS3TR-C的静止角速度均值或相对航向漂移。它持有统一网关租约，不直接打开
USB CDC；先确认`state=5`、IMU有效、故障码0和连续三帧左右轮速不超过
10 mm/s，再采集基线、按固定速度和固定时间连续越过三个减速带、立即取消并确认
停车，最后等待振动衰减并采集后测。定时运动只用于有人值守摸底，不进入比赛路径。

历史实车证据为PWM320、目标80 counts/20 ms，按9956 counts/2 m换算约804 mm/s；
因此本测试语义速度默认800 mm/s。该值是当前统一速度接口的等效目标，不保证当前
PWM上限恰好停在320。前进时间仍必须按现场净空显式提供。静止基线、衰减等待和后测
默认分别为10/5/10秒，可在命令中覆盖。首次运行先不设置两个阈值，结果会标记为`DATA_ONLY`；至少按相同
电池、方向、速度、停车点和静置时间重复5轮后，再根据正常地面与减速带数据冻结
`RESCUE_IMU_BUMP_MAX_BIAS_SHIFT_DPS`和
`RESCUE_IMU_BUMP_MAX_POST_DRIFT_DEG`。两个阈值都存在时才输出`PASS/FAIL`。

在`/etc/rescue-robot/robot_modes.env`中显式填写本车实测参数：

```text
# TODO: 速度和时间必须先架空并按现场净空确认，不能照抄占位符。
RESCUE_IMU_BUMP_TEST_ENABLED=false
# 省略时使用历史PWM320/80 counts档换算后的800 mm/s语义目标。
# RESCUE_IMU_BUMP_SPEED_MM_S=800
RESCUE_IMU_BUMP_DRIVE_SECONDS=<足够越过三个减速带且不超出净空的秒数，0.5..30>
# 可选覆盖；省略时分别使用10/5/10秒。
# RESCUE_IMU_BUMP_BASELINE_SECONDS=10
# RESCUE_IMU_BUMP_SETTLE_SECONDS=5
# RESCUE_IMU_BUMP_POST_SECONDS=10
# 首轮数据采集时不要设置以下两项；冻结验收阈值后再加入。
# RESCUE_IMU_BUMP_MAX_BIAS_SHIFT_DPS=<允许的前后零偏差，度/秒>
# RESCUE_IMU_BUMP_MAX_POST_DRIFT_DEG=<后测窗口允许的航向漂移，度>
```

完成架空方向/停车复核后，落地测试前把使能改为`true`，执行：

```bash
sudo robot-mode imu-bump-test
journalctl -fu robot-mode@imu-bump-test.service
```

原始逐帧记录写入`/home/sunrise/imu_bump_test_*.jsonl`，汇总写入同名
`.summary.json`。定时时间结束会立即取消，5秒内没有连续三帧停车确认则发送急停；
链路/STM32故障、IMU无效、采样序号缺失或静止采样阶段车轮转动也会终止测试。结束后执行
`sudo robot-mode stop`并确认左右轮速为0。首次落地必须有人扶住总电源，路径前后
留足净空；出现跳车、方向异常、异响、故障蜂鸣或无法停车时立即切断整车总电源。

```text
Windows UI / RDK Xbox gamepad / autonomous / calibration mode
                    ↓ semantic JSON over Unix socket
robot_gateway.py（唯一控制链路所有者）
                    ↓ USB CDC V1, CRC, 20 Hz motion, 10 Hz heartbeat
STM32统一执行固件
                    ↓ local PI/yaw/distance/servo limits/watchdogs
motors and servos
```

65 mm正式版本的前馈、PI、S曲线、距离、转向和安全限值只保存在STM32；
网关与模式只发送语义目标。遥控上限为前进3000 mm/s、倒车800 mm/s；
前进和倒车0～300为普通区，绝对速度300以上由STM32逐步开放到PWM1049，
W/S+A/D发送当前可调车体级线速度/角速度，60°/s只是实测上限；STM32使用冻结参数自动推导内外轮目标。后续电脑遥控和手柄映射只修改RDK/上位机，不再建立新的STM32模式固件；禁止继续使用历史`700`哨兵触发裸PWM。网关会自动回应
`TEAM_SELECTED`和`START_REQUEST`供比赛自主模式使用。电脑`remote`及RDK `gamepad`模式由网关直接在周期心跳中声明，STM32自动进入遥控运行态，不存在第二层遥控许可。正式合并版在底盘停车时读取PB3/PB4/PB5用于PC0方框舵机本地标定；自主模式仍保持原启动/红方/蓝方含义。UI断开、模式退出或心跳超时立即停车并关闭方框舵机。UI口令仅用于拒绝无关电脑的控制命令。

## 不可破坏的边界

- 只有`robot_gateway.py`可以打开正式设备`/dev/ttyACM0`；UART4回退时同样只能由网关打开`/dev/ttyS1`。
- 模式脚本不得发送原始PWM、方向GPIO或舵机脉宽。
- STM32继续负责四轮闭环、PWM/速度/积分限幅、通信与运动看门狗、堵转、IMU、低压和最终停车；PB5单键在自主模式仍是蓝方按钮。只有已认证remote/gamepad且底盘停车时，PB4+PB5组合才作为方框舵机PWM关闭键，不能替代整车物理急停或断电。
- 同一时刻只有一个模式持有控制租约；第二个模式会被拒绝。
- 模式退出或切换时，网关立即改为零速度并关闭两路舵机脉冲。
- UI按20 ms周期发送保持命令，全部松键即发零速；模式脚本卡住且150 ms没有刷新运动命令时，网关也先改为零速度。remote模式的STM32运动帧500 ms或心跳400 ms超时同样只死手停车，不永久锁止。自主模式仍保持严格的200/400 ms故障锁止。

## 目录

| 文件 | 用途 |
|---|---|
| `robot_gateway.py` | 唯一控制链路所有者、V1打包、租约、超时和遥测分发 |
| `gateway_client.py` | 所有模式使用的语义命令客户端 |
| `modes/remote_control.py` | Windows UI遥控及底盘/舵机隔离调试入口，监听TCP 8765 |
| `modes/gamepad_control.py` | RDK本地Xbox制式手柄：LT前进、RT倒车、左摇杆X转向、LB速度半区、RB死手 |
| `xpad-bind` | 为现场2.4 GHz接收器`3537:1098`加载xpad并生成`/dev/input/js*` |
| `modes/autonomous.py` | 有界自主动作运行器；视觉比赛策略未完成 |
| `modes/materials_approach.py` | 有人值守的最近物资对准与接近；复用remote运行态，不读取三个实体按钮 |
| `modes/imu_bump_test.py` | 有人值守的三个连续减速带IMU前后对照；有界定时前进、停车门控和JSON汇总 |
| `modes/wheel_encoder_calibration.py` | 65 mm轮逐轮手转10圈计数；只读SPD4且要求四路PWM为0 |
| `modes/wheel_rolling_calibration.py` | 65 mm轮落地零PWM直线手推距离，采集四轮counts/mm |
| `modes/yaw_feedforward_sweep.py` | Mode115专用：确认安全待机后授权45秒三段角速度前馈扫描并自动汇总 |
| `run_mode.py` | systemd模式入口 |
| `robot-mode` | `remote/gamepad/materials-approach/autonomous/chassis-test/servo-test/imu-bump-test/stop/status`切换命令 |
| `rescue-terminal` | 面向现场使用的简单终端命令，复用`robot-mode`和视觉systemd服务 |
| `install-terminal-shortcuts.sh` | 一次安装`remote mode`、`open camera`和`rescue ...`快捷命令 |
| `systemd/` | 网关和模式服务 |
| `missions/autonomous.json` | 当前默认禁用的自主任务文件 |

## 模式切换

### 简单终端命令

上传完整`rdk_control/`后只需安装一次：

```bash
cd /home/sunrise/rdk_control
sudo ./install-terminal-shortcuts.sh
source ~/.bash_aliases
```

以后在RDK终端直接执行：

```bash
remote mode
gamepad mode
materials test
chassis test
servo test
autonomous mode
open camera
close camera
stop all
show status
show logs
restart gateway
```

所有模式命令仍调用正式`robot-mode`，不会直接打开UART；`open camera`只启动`rescue-triggered-depth-verify.service`并打印网页地址，不启动材料接近或任何底盘动作。`stop all`先停止运动模式，再关闭视觉服务；`restart gateway`也先停车再重启网关。`materials test`仍受`RESCUE_MATERIAL_APPROACH_ENABLED`门控，`autonomous mode`在任务未启用时仍安全拒绝。`open`带其他参数时仍转交系统原有`/usr/bin/open`或`xdg-open`。

部署后在RDK执行：

```bash
sudo robot-mode remote
sudo robot-mode gamepad
sudo robot-mode materials-approach
sudo robot-mode autonomous
sudo robot-mode chassis-test
sudo robot-mode servo-test
sudo robot-mode imu-bump-test
sudo robot-mode stop
sudo robot-mode status
```

`robot-mode`会先停止旧模式；旧模式的Unix Socket断开会触发网关零速与双舵机关闭，然后再启动新模式。模式编号不会发送给STM32，STM32只识别基础动作。

- `remote`：电脑UI可调底盘与舵机。舵机仅在底盘命令为零时接受105～162°、1～60°/s标定命令，模式退出自动关闭两路脉冲。
- `gamepad`：读取RDK的`/dev/input/js*`。Xbox默认映射为左摇杆X轴0、LT轴2、RT轴5、LB按键4、RB按键5；LT/RT和转向均为线性输入。默认完整扳机行程对应0～50%速度，停车时按一次LB切到50%～100%，再按一次切回；RB必须持续按住。两扳机同时按下、RB松开、遥测不是`state=5/link=1/lfault=0`、500 ms无新遥测或手柄拔出都会立即停车。正式V1不允许原地旋转，所以只推左摇杆不会动车。
- 合并版实体方框调试：在`remote`或`gamepad`已进入`state=5`且四轮目标/PWM全为0时，PB3启用PC0并回135°，PB4增加5°，PB5减少5°，临时限于105～162°、速率10°/s；PB4+PB5立即关闭PC0。车辆一旦收到非零运动目标、模式退出、链路丢失、故障或急停，PC0自动关闭，停车后也必须重新按PB3才能恢复。PC1云台不受这些实体按键影响。
- `chassis-test`：同一UI只允许底盘命令，拒绝舵机命令。
- `servo-test`：同一UI只允许舵机命令，任何非零底盘命令都会被拒绝。
- `materials-approach`：读取视觉`alignment.json`。触发式深度架构的SEARCH阶段不运行StereoNet，因此停车采集3个不同序号的角度观测后，以+300 mm/s前进滚动弧线完成中轴对准；±60°/s仍为角速度上限，视觉角度正号转换为车辆右转负角速度，负号转换为车辆左转正角速度。距中线3个视觉带宽时开始S形降速，近中线最低8°/s，每50 ms角速度变化限制为6°/s。检测框覆盖率≥90%且连续确认≥2帧时，控制器在同一控制周期发送`cancel`；启动编排器随后建立停车请求，只有收到STM32连续3次左右轮速均≤10 mm/s的确认文件，才会向StereoNet放行6帧深度突发。单纯等待固定时间不能代替停车确认。深度客户端确认3个稳定样本后，控制器使用`z_m`发送一次`DISTANCE_MOVE_CMD`走到现有300 mm停距。该模式只走统一网关语义命令，不直接打开控制链路，也不修改STM32的PWM、PI、轮径、转向、低压或看门狗参数。

首次舵机脱杆测试优先执行`sudo robot-mode servo-test`；该有人值守模式和`remote`一样自动进入STM32 `state=5`，但RDK额外拒绝所有非零底盘命令。完成舵机测试后执行`sudo robot-mode stop`会关闭两路脉冲。

`servo-test`下误按WASD只会被UI忽略；即使收到非法底盘命令，RDK也只拒绝该条命令并保持TCP连接，不再触发循环重连。需要同时使用WASD和舵机时切换到`sudo robot-mode remote`。
- `autonomous`：运行RDK自主策略；当前默认任务文件禁用。

正式V1拒绝“线速度为0、角速度非0”的原地旋转命令，因此本模式保留已经实测冻结的四轮同向滚动转向。若必须改为真正原地旋转，需要另行扩展并实车标定STM32执行器，不能在RDK用裸PWM绕过。

以后增加直线标定、转向标定、视觉跟随等模式，只增加新的RDK模式客户端并复用`GatewayClient`，不得再增加独占USB CDC/UART的服务或为模式复制一套STM32固件。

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

`missions/autonomous.json`故意设置为`enabled=false`。`materials-approach`只是有人值守、单目标、单次接近联调层，不等于完整比赛自主模式。它要求环境变量`RESCUE_MATERIAL_APPROACH_ENABLED=true`才允许启动；对准不再使用固定5秒总超时，中心误差或覆盖率刷新最佳值时会继续S形修正，连续5秒没有有效改善才故障，并始终受15秒总硬上限约束。掉出90%后回到修正不会清零总上限。视觉结果过期、目标丢失、STM32不是remote就绪态、网关故障或阶段超时都会先发送取消/零速度再退出。场地感知和完整比赛任务状态机仍未完成；直接运行`autonomous`模式会安全拒绝，而不会让机器人盲动。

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
sudo install -m 0755 /home/sunrise/rdk_control/xpad-bind /usr/local/sbin/rescue-xpad-bind
sudo install -m 0644 /home/sunrise/rdk_control/systemd/rescue-xpad-bind.service /etc/systemd/system/

sudo install -d -m 0750 /etc/rescue-robot
sudo systemctl daemon-reload
sudo systemctl enable --now robot-gateway.service
```

`/etc/rescue-robot/robot_modes.env`至少配置：

```text
RESCUE_REMOTE_TOKEN=<至少8字符的独立遥控口令>
RESCUE_AUTONOMOUS_MISSION=/home/sunrise/rdk_control/missions/autonomous.json
RESCUE_ALIGNMENT_URL=http://127.0.0.1:8086/alignment.json
# 完成架空验收前保持false；有人值守开始单次接近测试时才改为true。
RESCUE_MATERIAL_APPROACH_ENABLED=false
# Xbox标准joydev映射通常不需要修改；诊断结果不同时才覆盖。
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

首次连接先运行20秒只读诊断，依次操作左摇杆X、LT、RT、LB和RB。该命令不连接网关，不会驱动车轮：

```bash
sudo /usr/bin/python3 /home/sunrise/rdk_control/run_mode.py gamepad \
  --diagnose --diagnose-seconds 20
```

Xbox常见输出分别是`axis 0`、`axis 2`、`axis 5`、`button 4`和`button 5`。若实际编号不同，以诊断结果修改环境文件。完整步骤见`../pc_remote_control/GAMEPAD_CONTROL_GUIDE.md`。

## 验证

```bash
python3 -m py_compile /home/sunrise/rdk_control/*.py /home/sunrise/rdk_control/modes/*.py
systemctl show robot-gateway.service -p ActiveState -p SubState -p MainPID -p NRestarts
fuser /dev/ttyACM0
sudo robot-mode remote
tail -f /home/sunrise/robot_gateway.log
```

`fuser /dev/ttyACM0`只能显示`robot_gateway.py`对应的一个进程。正式握手完成前必须保持四路PWM为0；只有STM32 `state=5`、`lfault=0`且电池已标定，才允许架空低速测试。

最近物资模式首次验收顺序：保持`RESCUE_MATERIAL_APPROACH_ENABLED=false`完成部署和语法/单元测试；确认视觉JSON序号持续更新、`angle_deg`偏左为负/偏右为正、网关独占串口、STM32为`state=5`且四路PWM0；架空车轮后才临时改为`true`并执行`sudo robot-mode materials-approach`，分别把目标放在画面左右侧验证前进和倒车时的车身转向方向、1.5 s倒车上限、800 ms全停换向和最终停车。落地近场测试必须先保证车后至少0.8 m净空并由人员扶住总电源，最后才测量相机深度基准到车体前沿的实际300 mm停距。每轮结束执行`sudo robot-mode stop`并确认PWM0。

## 故障恢复

- 普通切换：`sudo robot-mode stop`。
- 软件急停后：排除原因，复位STM32，并执行`sudo systemctl restart robot-gateway.service`生成新的网关会话，再重新选择模式。
- USB CDC被其他进程占用或未枚举：停止旧测试网关，确认`ls -l /dev/ttyACM*`和`fuser /dev/ttyACM0`后再启动正式网关。只有明确回退UART4时才检查`/dev/ttyS1`。
- 任何失控、异响、舵机堵转、过流或异常温升：优先点击“关闭两路舵机脉冲”并立即切断舵机BEC；若同时存在底盘异常则点击UI“紧急停止”，软件无效时切断整车总电源。PB5是蓝方选择按钮，不是急停键。
