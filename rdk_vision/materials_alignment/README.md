# 最近物资识别与中心范围对准

## 功能

该程序在 RDK X5 3.4.1 上完成以下处理：

1. 通过 132GS 双目相机和 StereoNet 获取左目图像及深度。
2. 使用四类别 YOLOv5 BPU 模型识别普通物资、核心物资、伤员和安全区。
3. 使用 HSV 颜色规则把浅蓝色正方体标为危险目标，并从可搬运目标中排除。
4. 排除安全区，只在具有有效深度的可搬运物资中选择最近目标。
5. 将目标底部中心与人工标定的两条中心边界比较。
6. YOLO检测框与车辆对准区域的面积重合率达到90%并连续满足2帧后显示“已对准”；覆盖率低于90%立即撤销对准，网页显示实际“框内覆盖”百分比。
7. 将安全区作为独立感知结果输出；默认同一检测框连续满足3帧、相邻帧IoU不低于0.30后才标记为稳定；稳定后允许最多5个推理帧短时漏检，超过限值立即清除。

当前视觉程序不会发送电机命令，也不会直接控制PWM；它只在`alignment.json`增加观测序号、单调时钟时间戳和现有停距，由独立的`rdk_control/modes/materials_approach.py`通过统一网关发送语义速度/距离命令。

## 安全区只读接口（第一步）

浏览器或上层状态机读取：

```text
http://10.62.87.204:8086/safe-zone.json
```

`state`取值为`waiting`、`absent`、`candidate`、`stable`或`held`。结果包含检测框、置信度、归一化中心、宽高和面积占比、连续确认帧数、观测序号与单调时钟时间戳。`held`表示当前帧没有检测到安全区，但仍在最多5帧的稳定结果保持窗口内；接口同时给出`observed_this_frame`、`held_during_dropout`、`missed_frames`和`allowed_missed_frames`，不得把保持帧冒充当前帧识别。消费者必须检查`stable=true`以及时间戳新鲜度；连续漏检超过保持上限或检测框跳变会立即撤销稳定状态。

可通过`--safe-zone-score`、`--safe-zone-confirm-frames`、`--safe-zone-lost-frames`和`--safe-zone-track-iou`调整阈值，默认分别为`0.25`、`3`、`5`和`0.30`。启动脚本提供对应的`SAFE_ZONE_SCORE`、`SAFE_ZONE_CONFIRM_FRAMES`、`SAFE_ZONE_LOST_FRAMES`和`SAFE_ZONE_TRACK_IOU`环境变量。

该接口目前只回答“画面里是否连续检测到同一个安全区”。它不提供安全区内部多边形、入口边界、距离、车辆是否已经进入或投放许可，因此不得直接驱动底盘。

### 物资区/伤员区分区（第二步）

正式规则规定红色或蓝色安全区由中间隔板等分为物资区和伤员区。用户已确认，以机器人从场地内正面朝向安全区入口时的相机视角为准，左半区是物资区，右半区是伤员区；程序已将`left`冻结为当前默认配置：

```bash
SAFE_ZONE_MATERIAL_SIDE=left SAFE_ZONE_DIVIDER_X_RATIO=0.50 \
  sudo -E ./start_ordinary_core_triggered_depth.sh
```

`SAFE_ZONE_MATERIAL_SIDE`只能取`left`、`right`或`unconfigured`，方向一律以上述相机视角为准。当前默认`left`。该参数现在只记录“左物资、右伤员”的场地方向，不再直接生成投放区域；如现场布置与确认基线不一致，必须改成`right`或退回`unconfigured`。

现场斜视图已经证明YOLO水平矩形框的像素中点不等于场地真实中线，因此旧`SAFE_ZONE_DIVIDER_X_RATIO=0.50`只作为兼容启动参数保留，禁止用于投放。当前接口固定输出`partition_method=projective_geometry_required`、`partition_configured=false`和`partition_state=geometry_unverified`，不再输出`divider_x_px`、`material_zone`或`casualty_zone`。后续必须通过安全区四角/真实隔板检测与透视变换取得稳定多边形分区；完成前，即使安全区整体检测为`stable`也不得自动投放。

## 文件

- `ordinary_core_nearest_align_web.py`：识别、深度、目标选择、对准判断和网页服务。
- `start_ordinary_core_nearest_align.sh`：一键启动 StereoNet 和主程序，包含温度保护。
- `vehicle_center_range_web.py`：在网页上通过四个任意控制点标定左右中心边界。
- `start_vehicle_center_range_web.sh`：启动中心范围标定工具。
- `camera_web.py`：ROS 图像订阅与网页 MJPEG 共用组件。
- `config/vehicle_center_range_config.example.json`：中心范围示例；不是实车标定结果。
- `models/README.md`：模型放置规则。

## RDK 部署

下面命令在 Windows PowerShell 执行，RDK 当前地址为 `10.62.87.204`：

```powershell
ssh sunrise@10.62.87.204 "mkdir -p /home/sunrise/gs132_web/models"

scp .\rdk_vision\materials_alignment\ordinary_core_nearest_align_web.py `
    .\rdk_vision\materials_alignment\start_ordinary_core_nearest_align.sh `
    .\rdk_vision\materials_alignment\vehicle_center_range_web.py `
    .\rdk_vision\materials_alignment\start_vehicle_center_range_web.sh `
    .\rdk_vision\materials_alignment\camera_web.py `
    sunrise@10.62.87.204:/home/sunrise/gs132_web/
```

首次部署示例配置时执行：

```powershell
scp .\rdk_vision\materials_alignment\config\vehicle_center_range_config.example.json `
    sunrise@10.62.87.204:/home/sunrise/gs132_web/vehicle_center_range_config.json
```

如果 RDK 上已有经过实车标定的 `vehicle_center_range_config.json`，不要执行上一条覆盖命令。

模型不纳入 Git。如果 RDK 上还没有该模型，请从模型实际保存位置另行复制。例如：

```powershell
scp .\competition_four_classes_yolov5s_v1_640x640_nv12.bin `
    sunrise@10.62.87.204:/home/sunrise/gs132_web/models/
```

请先在保存模型的本机目录中执行这条命令。RDK 上已存在并通过 `hrt_model_exec model_info` 检查时无需重复上传。

## 启动中心范围标定

登录 RDK 后：

```bash
cd /home/sunrise/gs132_web
chmod +x start_vehicle_center_range_web.sh start_ordinary_core_nearest_align.sh
sudo ./start_vehicle_center_range_web.sh
```

电脑浏览器打开：

```text
http://10.62.87.204:8087
```

拖动 `L1/L2` 和 `R1/R2` 四个点，使两条边界覆盖小车中轴线上摆放的物资。参数会保存到：

```text
/home/sunrise/gs132_web/vehicle_center_range_config.json
```

标定结束后按 `Ctrl+C`。

## 启动最近目标对准程序

确保没有其他程序占用 MIPI 相机或 StereoNet，然后执行：

```bash
cd /home/sunrise/gs132_web
sudo ./start_ordinary_core_nearest_align.sh
```

电脑浏览器打开：

```text
http://10.62.87.204:8086
```

当前默认值：

- StereoNet 相机帧率：`10.0 FPS`
- 连续对准确认：`2` 帧
- 水平角度中值窗口：`5` 帧
- YOLO 分数阈值：`0.25`
- 温度停止阈值：`82 °C`
- 深度目标数量：最近 `1` 个

可临时覆盖参数，例如：

```bash
sudo env FPS=10.0 ALIGN_CONFIRM_FRAMES=2 SCORE=0.20 \
  ./start_ordinary_core_nearest_align.sh
```

2026-08-27现场将相机和应用同时提高到15 FPS后，实际处理帧率由约10.05 FPS降到约7.1 FPS，单帧耗时由约92 ms升到123～141 ms，说明当前瓶颈是StereoNet与YOLO的BPU竞争而不是网页限速；默认继续使用10 FPS。要继续提高必须把图像接收、YOLO推理、深度配对和JPEG编码改成只保留最新帧的异步流水线，并实测BPU是否能真正并行，不能只提高`FPS`参数。

## 停止与故障处理

- 正常停止：在启动终端按 `Ctrl+C`。
- 若提示相机或 StereoNet 已运行，先停止此前启动的视觉程序，不要并行抢占 MIPI 主机。
- 网页无画面时，先确认启动终端仍持续收到相机帧，再检查 `8086` 端口和电脑到 RDK 的网络。
- 温度达到默认 `82 °C` 时，启动脚本会终止主程序和 StereoNet。
- 已加入有人值守的单次对准/接近控制层，但尚未完成架空和落地实车验收；异常时先执行`sudo robot-mode stop`，必要时立即切断电机主电源。

## 后续电控接口边界

`materials_approach.py`读取`alignment.json`但不把网页状态直接等同于电机执行命令。没有新鲜有效目标时，视觉与控制器均显式处于`searching`，底盘保持取消/零速；当前SEARCH只覆盖固定摄像头视野，不执行盲目巡航、原地旋转或未经标定的云台扫描。发现目标后，控制器先检查新鲜度和remote就绪状态并停车收集3个不同序号的规划样本，再以现有300 mm/s、±60°/s滚动转向对准；停车并连续确认ODOMETRY静止后，取3帧深度中位数，最后发送一次现有300 mm/s的正向距离动作。正式联调必须满足：

1. RDK 输出带版本、序号和 CRC 的协议帧。
2. STM32 对通信和运动命令分别设置超时。
3. 视觉目标丢失或进程退出时，STM32 自动停车。
4. STM32 保留速度限幅、急停和故障锁止的最终控制权。
