# 电脑WASD遥控简明步骤

## 启动

RDK先执行：

```bash
sudo systemctl enable --now robot-gateway.service
sudo robot-mode remote
systemctl status robot-gateway.service robot-mode@remote.service --no-pager -l
fuser -v /dev/ttyS1
ss -ltnp | grep ':8765'
```

Windows执行：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File `
  "G:\rescue robot\pc_remote_control\start_ui.ps1" `
  -RobotHost 10.62.87.204
```

## 电脑remote模式

1. UI认证成功，确认持续收到STM32遥测。
2. 网关直接通过周期心跳声明remote模式，不存在第二层遥控许可；不要按PB3/PB4/PB5。
3. 看到`state=5`后才能按W/S/A/D。

状态含义：

| state | 含义 |
|---:|---|
| 1～4 | 尚未收到有效remote模式心跳或安全条件未满足，保持停车 |
| 5 | 正式运行，可接受WASD |
| 7 | 故障锁止，排故并复位 |

PB3/PB4/PB5只用于比赛自主启动，不参与电脑遥控。

正式名义分压版应同时显示近似`battery`和`raw`。3S正常工作时`raw`必须高于1218且不超过1800；低于1218连续500 ms或高于1800会锁止。若仍显示`battery=0`，说明STM32尚未烧入当前正式HEX。

## 停车

- 普通停车：松开所有方向键；窗口失焦也会自动零速。
- 模式退出：先松键，再在RDK执行`sudo robot-mode stop`。
- 紧急停止：点UI红色按钮；锁止后必须排故、复位、重新握手。
- 方向错误、异响、堵转、车轮抬起或软件状态不明：立即切断整车总电源。

第一次运动必须架空四轮，先各做1秒W、S、W+A、W+D；不得直接落地高速测试。
