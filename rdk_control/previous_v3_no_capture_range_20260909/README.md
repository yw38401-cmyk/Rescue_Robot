# 无套取范围的历史 v3 归档

## 归档身份

- 历史源码基线：Git 提交 `5ddf459`，提交时间 2026-09-09 22:40:14 +0800。
- 选择原因：这是包含截图所列 `green_capture.py`、`materials_approach.py`、
  `run_mode.py`、`robot-mode`、`simple_target_policy.py` 及对应测试的最后一个明确
  历史提交；该提交尚未出现 `vehicle_capture_range`、`capture_range_inside` 或
  `visual_capture_stop`。
- `rdk_control/` 和 `rdk_vision/final_materials_control_runtime_v3/` 中的历史文件
  均从该提交原样提取，没有从当前工作区倒推或手工删改。
- `capture_range_reference/` 来自 2026-09-10 当前本地工作区，仅供后续设计参考，
  不属于历史 v3，也没有接入历史运行入口。

## 这一版实际实现的流程

`green-capture` 只接受精确类别 `ordinary_green_cube`。启动后先在停车状态把方框
置于 135°，然后执行单目搜索和中心范围对准。对准停车后仍会切换到双目深度，
根据深度计算定距离动作：先行驶到抬框位置，停车并把方框升到 160°，再执行第二段
定距离前进，最后停车并把方框降回 135°。

因此，这一版：

- 没有读取或绘制套取梯形；
- 没有根据物资进入套取范围停车；
- 仍依赖双目深度和定距离动作；
- 不能把 `capture_range_reference/` 中的文件放进去就视为已经完成闭环接入。

## 截图对应的运行命令

截图中的视觉服务名是 `rescue-final-materials-vision.service`，网页端口是 8086：

```bash
sudo systemctl restart rescue-final-materials-vision.service
sleep 15
curl -fsS http://127.0.0.1:8086/alignment.json
sudo journalctl -fu rescue-final-materials-vision.service
```

确认画面、绿色物块和车辆前方安全后，在另一个终端运行：

```bash
sudo robot-mode stop
sudo systemctl restart robot-gateway.service

sudo env RESCUE_GREEN_CAPTURE_ENABLED=true \
  /usr/bin/python3 -u /home/sunrise/rdk_control/run_mode.py green-capture \
  2>&1 | tee /home/sunrise/green_capture_run.log
```

注意：归档内 v3 自带的 systemd 文件名是
`rescue-final-materials-fast-vision.service`，而截图使用的是 RDK 当时已安装的
`rescue-final-materials-vision.service`。二者不能仅凭名称互换。此处保留截图命令
作为版本识别依据，不表示已经在本机或 RDK 重新部署验证。

## 套取范围标定参考

按用户确认，本归档把
`D:\rescue-robot\rdk_vision\materials_alignment\vehicle_capture_range_web.py`
作为当前套取范围标定参考主文件。`capture_range_reference/` 保存：

- `vehicle_capture_range_web.py`：四点梯形网页标定程序；
- `capture_range_config.py`：配置校验和保存逻辑；
- `camera_web.py`：网页相机辅助模块；
- `start_vehicle_capture_range_web.sh`：单目左相机标定入口；
- `vehicle_capture_range_config.example.NOT_CALIBRATED.json`：未标定示例。

技术上，Python 文件定义标定页面、四点顺序、坐标系和保存流程；每次实操点击得到
的四个具体坐标由它写入 `vehicle_capture_range_config.json`。本机
`D:\rescue-robot` 中没有这一输出 JSON。当前唯一 JSON 的 `calibrated` 为 `false`，
所以已改成带 `example.NOT_CALIBRATED` 的文件名，严禁把它冒充实测四点。已知实车
标定输出文件保存在 RDK：

```text
/home/sunrise/gs132_web/vehicle_capture_range_config.json
```

需要补入本归档时，可在 Windows PowerShell 执行：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/gs132_web/vehicle_capture_range_config.json `
  "D:\rescue-robot\previous_v3_no_capture_range_20260909\capture_range_reference\vehicle_capture_range_config.json"
```

复制后必须确认文件包含 `"calibrated": true`、分辨率 `640×544`，并保留点序
`top_left → top_right → bottom_right → bottom_left`。

## 后续可参考：全程禁用深度的套取策略

这只是设计建议，当前归档没有实现：

1. 全程只运行与标定一致的单目左相机 `640×544` 处理链路，不启动双目相机、
   StereoNet、深度快照或相机模式切换。
2. 保留现有绿色类别精确锁定、中心线对准、视觉新鲜度、网关状态和停车确认。
3. 中心对准后先 `cancel`，连续三帧编码器零速后把方框升到 160°。
4. 恢复单目新鲜帧后，以低速直行；只有同一绿色物资的完整检测框进入四点梯形并
   连续确认若干帧才停车。
5. 停车后再次等待连续三帧编码器零速，再把方框降至 135°。
6. 单目观测过期、目标身份变化、非绿色/危险类别、梯形配置错误、最大时间或最大
   里程任一越界都必须立即停车并锁存故障。
7. 最大里程应使用编码器独立限制，最大时间只作第二重边界；不得因为禁用深度而
   删除通信看门狗、堵转、低压、急停或默认停车保护。

这种方案可以完全避开当前双目切换和深度超时问题，但距离不再由深度确定，安全性
取决于单目近场检测稳定性、梯形实测位置、低速制动距离以及编码器最大行程边界，
必须先架空验证，再在有人值守和可立即断电条件下逐级落地测试。

## 安全停止

```bash
sudo robot-mode stop
sudo systemctl stop rescue-final-materials-vision.service
```

软件停止无效时立即按 PB5 急停，并切断车辆总电源和舵机 BEC。
