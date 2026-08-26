# 65 mm轮正式固件与电脑遥控操作说明

> 工程：`G:\rescue robot\stm32_firmware`
> RDK：`sunrise@10.62.87.204`
> 调试器：ST-Link；OpenOCD必须使用`interface/stlink.cfg`

## 1. 架构和参数归属

- 65 mm轮径、四轮前馈、速度PI、S曲线、距离、转向及安全限值只保存在STM32。
- Windows和RDK只发送速度、距离、停止等语义命令，不发送裸PWM，不复制底盘参数。
- `rdk_control/robot_gateway.py`是`/dev/ttyS1`唯一所有者；遥控和后续手柄模式只是互斥网关客户端。
- 当前电脑遥控包络：直行前进0～3000 mm/s，倒车固定使用实测300 mm/s；W/S+A/D固定使用Mode116/117/120实测60°/s滚动转向，内/外轮基线6/66 counts/20 ms、PWM上限1049；禁止原地转。

## 2. 当前安全门状态

V1握手、CRC、通信/运动看门狗、紧急停止、IMU新鲜度、堵转和IWDG已经接入。remote模式采用500 ms运动死手和400 ms心跳死手，超时立即停车但不永久锁止；自主模式仍按200/400 ms严格锁止。控制板手册明确PC3为100 kΩ/10 kΩ分压；受整车结构限制无法装车同步使用万用表，本版采用名义11:1参数，并以原始ADC直接保护：

```c
#define BATTERY_MONITOR_CALIBRATED          1U
#define BATTERY_MONITOR_LOW_THRESHOLD_RAW 1218U
#define BATTERY_MONITOR_MAX_PLAUSIBLE_RAW 1800U
```

低于1218连续500 ms锁止（名义约10.8 V），高于1800视为3S采样链路异常并锁止。UI的`battery`只作近似诊断；旧实车日志`raw=1314～1320`约11.65 V，位于允许区间。该方案满足粗略低压保护，不等同精密电压标定。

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
- 大小：Code 26828、RO 1128、RW 324、ZI 3596
- SHA-256：`5B8149233580B51B8834138F482E91D099A6633A2D66BCC0B76AE6A7AB6DA67C`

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
fuser -v /dev/ttyS1
ss -ltnp | grep ':8765'
```

验收条件：`/dev/ttyS1`只能由`robot_gateway.py`占用，`8765`由遥控模式监听。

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
3. `raw<=1218`持续500 ms应进入低压锁止；`raw>1800`应立即作为采样故障锁止。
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

## 9. 安全停止

- 普通停车：松开W/S/A/D，再执行`sudo robot-mode stop`。
- 软件急停：点击UI红色“紧急停止”；STM32进入故障锁止。
- 方向错误、异响、堵转、抬轮或软件状态不明：立即切断整车总电源。
- 故障后不得靠连续重发命令恢复；排除原因并复位STM32。电脑遥控重新启动remote模式，自主比赛才重新选阵营并完成握手。
