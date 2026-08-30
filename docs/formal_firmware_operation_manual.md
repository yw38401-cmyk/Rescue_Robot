# 65 mm轮正式固件与电脑遥控操作说明

> 工程：`G:\rescue robot\stm32_firmware`
> RDK：`sunrise@10.62.87.204`
> 调试器：ST-Link；OpenOCD必须使用`interface/stlink.cfg`

## 1. 架构和参数归属

- 65 mm轮径、四轮前馈、速度PI、S曲线、距离、转向及安全限值只保存在STM32。
- Windows和RDK只发送速度、距离、停止等语义命令，不发送裸PWM，不复制底盘参数。
- `rdk_control/robot_gateway.py`是正式USB CDC设备`/dev/ttyACM0`唯一所有者；遥控和后续手柄模式只是互斥网关客户端，UART4仅作明确启用的回退链路。
- 当前电脑遥控包络：直行前进0～3000 mm/s；倒车使用独立滑条，默认300、最高800 mm/s；滚动转向5～60°/s可调。A/D单按按前进滑条速度向前转向，W/S+A/D分别为前进/倒车转向；STM32按`v/omega`和冻结锚点动态推导内外轮目标，60°/s只作为实测上限。禁止原地转。

## 2. 当前安全门状态

V1握手、CRC、通信/运动看门狗、紧急停止、IMU新鲜度、堵转和IWDG已经接入。remote模式采用500 ms运动死手和400 ms心跳死手，超时立即停车但不永久锁止；自主模式仍按200/400 ms严格锁止。PC3在2026-08-27使用整车主电源入口可调电源完成10.85～12.60 V静态标定，等效分压倍率为10.950:1，并以原始ADC直接保护：

```c
#define BATTERY_MONITOR_CALIBRATED          1U
#define BATTERY_MONITOR_LOW_THRESHOLD_RAW 1190U
#define BATTERY_MONITOR_MAX_PLAUSIBLE_RAW 1800U
```

低于1190连续500 ms锁止（实测对应3S 10.50 V，单节3.50 V），高于1800视为3S采样链路异常并锁止。低压监视每次上电即运行，锁存后停车并让PA10持续长鸣，不依赖RDK、按钮或运动许可。UI的`battery`使用10.950:1静态换算；电源面板值未经外部万用表复核，带载压降仍须实车验收。

## 3. Windows构建与核验

```powershell
cd "G:\rescue robot"

& ".\stm32_firmware\tests\run_host_tests.ps1"
& ".\rdk_control\run_host_tests.ps1"

& "D:\Keil5\UV4\UV4.exe" `
  -b "G:\rescue robot\stm32_firmware\MDK-ARM\stm32_firmware.uvprojx" `
  -j0

Get-FileHash `
  ".\stm32_firmware\MDK-ARM\stm32_firmware\stm32_firmware.hex" `
  -Algorithm SHA256
```

本次产物：

- Keil：`0 Error(s), 0 Warning(s)`
- 大小：Code 28800、RO 1128、RW 340、ZI 3652
- SHA-256：`3267DEEB5AB830C353FBCC1CB7BA92430524106B8F28E96D87FD9CF0F93BA21E`

## 4. 上传HEX和统一网关

Windows PowerShell：

```powershell
scp -O `
  "G:\rescue robot\stm32_firmware\MDK-ARM\stm32_firmware\stm32_firmware.hex" `
  sunrise@10.62.87.204:/home/sunrise/rescue_robot_formal_65mm_v1.hex

ssh sunrise@10.62.87.204 `
  "rm -rf /home/sunrise/rdk_control_upload"

scp -O -r `
  "G:\rescue robot\rdk_control" `
  sunrise@10.62.87.204:/home/sunrise/rdk_control_upload
```

RDK：

```bash
sudo systemctl disable --now pc-remote-bridge.service || true
sudo robot-mode stop || true
sudo systemctl stop robot-gateway.service || true

sudo install -d -o sunrise -g sunrise /home/sunrise/rdk_control
sudo cp -a /home/sunrise/rdk_control_upload/. /home/sunrise/rdk_control/
sudo install -m 0644 /home/sunrise/rdk_control/systemd/robot-gateway.service /etc/systemd/system/
sudo install -m 0644 /home/sunrise/rdk_control/systemd/robot-mode@.service /etc/systemd/system/
sudo install -m 0755 /home/sunrise/rdk_control/robot-mode /usr/local/sbin/robot-mode
sudo systemctl daemon-reload

sudo install -d -m 0755 /etc/rescue-robot
sudo sh -c 'umask 077; printf "%s\n" "RESCUE_REMOTE_TOKEN=请替换为至少8位口令" > /etc/rescue-robot/robot_modes.env'
```

## 5. 用ST-Link烧录

先架空四轮并断开舵机BEC：

当前包含两路舵机标定执行层的正式HEX SHA-256必须为：

`3267DEEB5AB830C353FBCC1CB7BA92430524106B8F28E96D87FD9CF0F93BA21E`

```bash
sha256sum /home/sunrise/rescue_robot_formal_65mm_v1.hex

sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/rescue_robot_formal_65mm_v1.hex verify reset exit"
```

必须看到`Verified OK`。若出现`unable to find a matching CMSIS-DAP device`，说明配置文件用错；本车是ST-Link。

## 6. 启动统一网关和电脑界面

RDK：

```bash
sudo systemctl enable --now robot-gateway.service
sudo robot-mode remote

systemctl status robot-gateway.service robot-mode@remote.service --no-pager -l
fuser -v /dev/ttyACM0
ss -ltnp | grep ':8765'
```

验收条件：`/dev/ttyACM0`只能由`robot_gateway.py`占用，`8765`由遥控模式监听。

Windows：

```powershell
cd "G:\rescue robot"
powershell -ExecutionPolicy Bypass -File `
  ".\pc_remote_control\start_ui.ps1" `
  -RobotHost 10.62.87.204 `
  -Port 8765
```

电脑remote启动顺序固定为：

1. UI认证成功并持续显示V1遥测。
2. `robot-mode remote`使网关直接在周期心跳中声明remote模式，不存在第二层遥控许可；PB3/PB4/PB5不参与电脑遥控。
3. 等待UI显示`state=5`。
4. 只有`state=5`才允许按住W/S/A/D；UI、remote客户端和网关均每20 ms刷新保持命令，全部松键、窗口失焦或断开使用高优先级`release→cancel`零速路径，网关最多再等一个20 ms UART周期，STM32收到后当周期四PWM清零。模式退出或心跳超时会撤销运动门。

比赛自主模式仍保留PB4/PB5选阵营和PB3启动，不受remote旁路影响。

## 7. 电池ADC名义保护核验

首次上电只做静态核验，四轮必须架空：

1. 启动网关和UI，三个实体按钮均不操作，确认持续收到正式V1遥测。
2. 记录`battery`和`raw`；当前已知正常参考为`raw=1314～1320`。
3. `raw<1190`持续500 ms应进入低压锁止；`raw=1190`不得锁止；`raw>1800`应立即作为采样故障锁止。
4. 若正常电池仍显示`battery=0`，说明烧录的不是本页哈希对应的当前HEX。
5. 将来若结构允许同步测量，只修正近似显示倍率，不得放宽原始欠压门限而不做负载验证。

## 8. 标定后首次架空验收

1. 上电至`state=5`全过程四PWM必须为0。
2. 按W 1秒：四轮均向前；松键后受控停车。
3. 按S 1秒：四轮均向后；前后换向间必须观察到至少800 ms零PWM死区。
4. 分别W+A、W+D各1秒，只做四轮同向小半径弧线，禁止原地转。
5. 停止运动帧但保留心跳：500 ms内应自动停车，不出现`0x0003`，恢复按键后可继续。
6. 停止网关心跳：400 ms后应自动停车，不出现`0x0002`；恢复remote心跳并重新显示`state=5`后可继续。
7. 急停后普通命令不得恢复，必须排故并复位STM32。

架空全部通过后，才允许落地从80 mm/s短直线开始；电脑遥控不能替代实车方向、停车距离和打滑验收。

## 9. 两路舵机首次使能

1. 四轮架空，两个舵机都脱开机构连杆；舵机使用匹配铭牌的限流BEC并与STM32共地，禁止直连满电3S。
2. 执行`sudo robot-mode servo-test`并打开同一UI；确认`state=5`。该模式在RDK端拒绝所有非零底盘命令。
3. 勾选舵机台架确认框，最大速率先设1°/s；单独向PC0发送135°，观察稳定后立即点“关闭两路舵机脉冲”。
4. PC1重复135°测试；确认无异响、堵转、过流和异常温升后，才分别做130°和140°小步测试。
5. 当前105～162°只是脱杆标定包络。连杆接回前必须记录两路实际方向、安全最小/最大角、BEC峰值电流和5分钟温升。

异常时先点“关闭两路舵机脉冲”并切断舵机BEC；若底盘同时异常，再点UI紧急停止或切断整车总电源。

## 9. 安全停止

- 普通停车：松开W/S/A/D，再执行`sudo robot-mode stop`。
- 软件急停：点击UI红色“紧急停止”；STM32进入故障锁止。
- 方向错误、异响、堵转、抬轮或软件状态不明：立即切断整车总电源。
- 故障后不得靠连续重发命令恢复；排除原因并复位STM32。电脑遥控重新启动remote模式，自主比赛才重新选阵营并完成握手。
