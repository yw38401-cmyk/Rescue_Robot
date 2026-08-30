# 智能救援机器人完整启动指令

> 更新时间：2026-08-30
> RDK 地址：`10.62.87.204`
> RDK 用户：`sunrise`
> 本文按顺序执行。任何一步不符合“允许继续条件”，立即停止，不要跳到后面的车辆启动步骤。

## 0. 随时可用的安全停止

在 RDK 终端执行：

```bash
sudo robot-mode stop
```

确认材料模式已经停止：

```bash
systemctl is-active robot-mode@materials-approach.service
```

正常应输出：

```text
inactive
```

如果车辆方向错误、持续转动、命令无响应或软件停车失败，立即关闭整车总电源。

---

## 1. 从 Windows 连接 RDK

在 Windows PowerShell 执行：

```powershell
ssh sunrise@10.62.87.204
```

需要密码时输入 RDK 登录密码。

后续标有 `bash` 的指令均在这个 RDK 终端中执行。

---

## 2. 首次更新时上传文件

只有本地代码或固件发生更新时才执行本节。日常启动直接跳到第 5 节。

在 Windows PowerShell 执行：

```powershell
scp -O `
  "F:\rescue robot\stm32_firmware\MDK-ARM\stm32_firmware\stm32_firmware.hex" `
  sunrise@10.62.87.204:/home/sunrise/rescue_odometry_fix.hex

scp -O `
  "F:\rescue robot\rdk_control\modes\materials_approach.py" `
  sunrise@10.62.87.204:/home/sunrise/materials_approach.py
```

当前正式 HEX 的 SHA-256 应为：

```text
151A0BA48C19E59703C851BC21FA077F5781279DE6779683DE1B598BA306C805
```

---

## 3. 首次更新时烧录 STM32 并更新控制脚本

### 3.1 核对 HEX

在 RDK 执行：

```bash
sha256sum /home/sunrise/rescue_odometry_fix.hex
```

必须与下面的小写哈希完全一致：

```text
151a0ba48c19e59703c851bc21fa077f5781279de6779683de1b598ba306c805
```

### 3.2 停止控制服务并烧录

```bash
sudo robot-mode stop || true
sudo systemctl stop robot-gateway.service

sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/rescue_odometry_fix.hex verify reset exit"
```

必须看到：

```text
** Verified OK **
```

没有出现 `Verified OK` 时禁止继续。

### 3.3 安装控制脚本并恢复网关

```bash
sudo install -m 0644 \
  /home/sunrise/materials_approach.py \
  /home/sunrise/rdk_control/modes/materials_approach.py

python3 -m py_compile \
  /home/sunrise/rdk_control/modes/materials_approach.py \
  /home/sunrise/rdk_control/protocol.py \
  /home/sunrise/rdk_control/robot_gateway.py

sudo systemctl restart robot-gateway.service
sleep 3
systemctl status robot-gateway.service --no-pager -l
```

允许继续条件：

```text
Active: active (running)
```

---

## 4. 烧录后只读检查 ODOMETRY 轮速帧

车辆必须静止。本检查不发送非零运动命令。

```bash
cd /home/sunrise/rdk_control

python3 - <<'PY'
import json
import socket
import time

path = "/run/rescue-robot/control.sock"
sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
sock.settimeout(1.0)
sock.connect(path)
sock.sendall(
    b'{"type":"hello","protocol":1,"mode":"odometry-check"}\n'
)

buffer = b""
found = 0
deadline = time.monotonic() + 6.0

while time.monotonic() < deadline and found < 8:
    try:
        chunk = sock.recv(4096)
    except socket.timeout:
        continue

    if not chunk:
        break

    buffer += chunk
    while b"\n" in buffer:
        raw, buffer = buffer.split(b"\n", 1)
        message = json.loads(raw.decode("utf-8"))

        if (
            message.get("type") == "stm32_message"
            and "left_speed_mm_s" in message
            and "right_speed_mm_s" in message
        ):
            print(message)
            found += 1

sock.close()

if found < 3:
    raise SystemExit("FAILED: no continuous ODOMETRY frames")

print("ODOMETRY_OK")
PY
```

允许继续条件：

- 连续收到至少 3 帧轮速；
- 静止时左右轮速为 `0` 或绝对值不超过 `10 mm/s`；
- 最后显示 `ODOMETRY_OK`。

若失败，执行 `sudo robot-mode stop`，禁止启动材料模式。

---

## 5. 安装视觉 systemd 服务

只需首次安装一次。服务已经存在时可直接跳到第 6 节。

### 5.1 检查启动脚本

```bash
ls -l /home/sunrise/gs132_web/start_ordinary_core_triggered_depth.sh
```

文件不存在时禁止继续，需要重新上传 `rdk_vision/triggered_depth_runtime/` 中的视觉运行文件。

### 5.2 创建正式服务

```bash
sudo chmod +x /home/sunrise/gs132_web/start_ordinary_core_triggered_depth.sh

sudo tee /etc/systemd/system/rescue-triggered-depth-verify.service >/dev/null <<'EOF'
[Unit]
Description=Rescue robot persistent SEARCH and triggered depth
After=network-online.target robot-gateway.service
Wants=network-online.target

[Service]
Type=simple
Environment=HOME=/root
ExecStart=/home/sunrise/gs132_web/start_ordinary_core_triggered_depth.sh
Restart=on-failure
RestartSec=3
TimeoutStopSec=20
KillMode=control-group

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
```

本文默认不执行 `systemctl enable`，避免车辆每次开机自动占用相机。每次使用时手动启动视觉服务。

---

## 6. 每次使用时启动并检查视觉

先把目标物资移出摄像头画面，然后执行：

```bash
sudo robot-mode stop || true
sudo systemctl restart rescue-triggered-depth-verify.service
sleep 20

systemctl status rescue-triggered-depth-verify.service --no-pager -l
cat /tmp/ordinary_core_triggered_depth.phase 2>/dev/null || true
curl -s http://127.0.0.1:8086/alignment.json
```

允许继续条件：

- 服务的持续运行时间应接近等待的 20 秒，不能只有几十或几百毫秒；
- `Active: active (running)`；
- 阶段最终进入 `SEARCH`，不能长期停在 `CAMERA_STARTING`；
- `curl` 返回有效 JSON，目标移出画面时状态应为 `waiting` 或 `searching`。

视觉预检完成后先停止它，避免目标意外进入画面并在材料控制器上线前触发停车握手：

```bash
sudo systemctl stop rescue-triggered-depth-verify.service
sudo systemctl reset-failed rescue-triggered-depth-verify.service
```

注意：终端中的 URL 必须是裸地址：

```text
http://127.0.0.1:8086/alignment.json
```

不能粘贴成：

```text
[http://127.0.0.1:8086/alignment.json](http://127.0.0.1:8086/alignment.json)
```

### 6.1 视觉服务反复重启或卡在 CAMERA_STARTING

先停止材料模式：

```bash
sudo robot-mode stop
```

再收集本次日志：

```bash
sudo systemctl status rescue-triggered-depth-verify.service \
  --no-pager -l

sudo systemctl show rescue-triggered-depth-verify.service \
  -p ActiveState \
  -p SubState \
  -p NRestarts \
  -p ExecMainStatus \
  -p Result

sudo journalctl \
  -u rescue-triggered-depth-verify.service \
  -n 120 \
  --no-pager -l

pgrep -af 'mipi_cam|stereonet_model_node|ordinary_core_nearest_align'
```

把完整输出保存并交给维护人员。在视觉恢复前禁止继续第 7 节。

---

## 7. 启动材料搜索与接近模式

仅在第 4 节 ODOMETRY 和第 6 节视觉检查均通过后执行。必须先启动材料控制，再启动视觉；否则视觉可能先锁存目标并进入 `SEARCH_WAIT_TARGET_CLEAR`：

```bash
sudo systemctl set-environment RESCUE_MATERIAL_APPROACH_ENABLED=true
sudo robot-mode materials-approach
sleep 3

systemctl status robot-mode@materials-approach.service --no-pager -l
sudo journalctl \
  -u robot-mode@materials-approach.service \
  -n 40 \
  --no-pager -l

sudo systemctl start rescue-triggered-depth-verify.service
sleep 20
systemctl status rescue-triggered-depth-verify.service --no-pager -l
cat /tmp/ordinary_core_triggered_depth.phase 2>/dev/null || true
```

允许继续条件：

```text
materials approach: start -> searching
```

如果日志只显示以前日期的内容，请务必保留 `sudo journalctl` 前面的 `sudo`。

---

## 8. STM32 实体按键说明

当前有人值守的 `materials-approach` 联调明确使用网关 `remote` 运行语义，不读取 PB3/PB4/PB5，因此本流程不等待实体按键。实体按键只在以后恢复正式自主比赛握手时使用；届时流程为：

1. 红方按 PB4，蓝方按 PB5，只选择一个阵营；
2. 等待阵营确认；
3. 按 PB3 启动；
4. 操作人员退到安全位置，手保持在总电源旁；
5. 最后才把目标物资放入摄像头画面。

目标偏离中心时，车辆以滚动弧线进行视觉对准。连续对准后应立即取消转动；只有连续收到 3 帧 STM32 零轮速确认后才允许触发深度，并发送一次定距离接近动作。

触发深度时会保存SEARCH锁定的物资类别和帧序号。DEPTH只返回唯一一个同模型类别目标的稳定深度；它不会再用DEPTH人工走廊重新决定“哪一个是目标”。若没有同类候选、出现多个同类候选、锁定过期或深度不稳定，车辆不会前进。两套标定文件仍各自保留，独立DEPTH诊断仍使用深度走廊。

若前进滚动转向连续5秒没有让目标误差收敛，控制器只允许一次恢复：立即取消前进，按同一车体转向方向倒车最多1.5秒，完整停车0.8秒后再重新前进判断。再次无进展或总对准时间达到15秒会停车并进入故障；倒车前必须确认车后至少留出0.5米空地。

---

## 9. 运行时观察指令

新开一个 RDK 终端，执行：

```bash
sudo journalctl \
  -u robot-mode@materials-approach.service \
  -f -n 30
```

再开一个终端观察视觉：

```bash
watch -n 0.5 '
echo PHASE=$(cat /tmp/ordinary_core_triggered_depth.phase 2>/dev/null)
curl -s http://127.0.0.1:8086/alignment.json
'
```

退出观察使用 `Ctrl+C`，不会自动停止车辆。需要停车时必须执行：

```bash
sudo robot-mode stop
```

---

## 10. 正常结束

```bash
sudo robot-mode stop
sudo systemctl stop rescue-triggered-depth-verify.service

systemctl is-active robot-mode@materials-approach.service
systemctl is-active rescue-triggered-depth-verify.service
systemctl status robot-gateway.service --no-pager -l
```

预期结果：

- 材料模式：`inactive`；
- 视觉服务：`inactive`；
- UART 网关：`active (running)`；
- 车辆四轮完全停止。

## 当前尚未完成的实车验证

- 前进无进展后一次1.5秒倒车转向恢复的方向、后方净空和重新收敛；
- 目标进入近场或视觉盲区后的最终车头距离。

首次验证必须有人值守、场地清空，并随时准备切断总电源。
