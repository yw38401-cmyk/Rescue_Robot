# 电脑端安全遥控 UI

该工具复用已经验收的独立 Mode72 V1 主动链路，不修改正式比赛固件。

```text
Windows Tkinter UI
        ↓ TCP + 口令 + 20 Hz死手命令
RDK pc_remote_bridge.py
        ↓ UART4 V1固定16字节帧
STM32 Mode72
        ↓ 四轮PI、IMU角速度环、PWM限幅、堵转和看门狗
四轮底盘
```

当前Mode72电脑遥控开放：

- `W`：前进；
- `S`：受限倒车，最高150 mm/s；
- `A/D`：左右转向，最高40°/s；可与`W/S`组合；
- 松开方向键、按钮松开或窗口失焦：普通停车；
- 红色按钮：V1紧急停止，STM32锁止，必须排除原因后复位；
- 原地旋转明确禁用，不能绕过当前Mode72的安全包络。

遥控版堵转保护不会被关闭。它按每个20 ms控制周期的实际轮目标累计
期望编码器进展，800 ms内低于累计目标的5%且少于最低15计数才锁止；
这样不会把200 ms换向停顿和S曲线爬升误算成整段高速堵转。某轮完全
不转仍会锁止，通信失联、运动命令超时、IMU故障和急停阈值不变。

UI使用Python标准库Tkinter。RDK桥依赖现有的`pyserial`。

## 运行

先在RDK运行桥，口令至少8个字符：

```bash
sudo python3 /home/sunrise/pc_remote_control/pc_remote_bridge.py \
  --serial-port /dev/ttyS1 \
  --baud 115200 \
  --bind 0.0.0.0 \
  --port 8765 \
  --token '替换成自己的口令' \
  --max-linear 300 \
  --max-angular 400 \
  --log /home/sunrise/pc_remote_bridge.log
```

Windows运行：

```powershell
python "G:\rescue robot\pc_remote_control\windows\robot_remote_ui.py" --host 192.168.1.204 --port 8765 --token "在本机提供口令" --auto-connect
```

也可以直接运行根目录下的`start_ui.ps1`，按提示输入口令；脚本不会把口令写入仓库。

连接成功后由Mode72自动完成IMU校准，并在认证链路就绪后自动进入零速可遥控待机；无需PB3。连接就绪短鸣一次，进入可遥控状态短鸣两次。必须先架空验证，再允许低速落地。

RDK长期运行时安装本目录中的`rdk/pc-remote-bridge.service`，并在
`/etc/rescue-robot/pc_remote_bridge.env`中设置`RESCUE_REMOTE_TOKEN`。
服务配置为开机自启和异常退出自动重启，并与Mode73～Mode76旧测试服务互斥，
避免多个进程同时占用UART4。

## 失联行为

- UI每50 ms发送一条带递增序号的命令。
- 非零运动期间150 ms没有新电脑命令，RDK仍健康时立即下发零速并释放客户端槽位。
- RDK桥或UART本身失联后，STM32从最后一条合法运动帧起200 ms触发运动看门狗，立即停车并锁止。
- 锁止后普通网络命令不能恢复，必须人工确认安全并复位STM32。
