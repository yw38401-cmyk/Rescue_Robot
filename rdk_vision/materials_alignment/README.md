# 最近物资识别与中心范围对准

## 功能

该程序在 RDK X5 3.4.1 上完成以下处理：

1. 通过 132GS 双目相机和 StereoNet 获取左目图像及深度。
2. 使用四类别 YOLOv5 BPU 模型识别普通物资、核心物资、伤员和安全区。
3. 使用 HSV 颜色规则把浅蓝色正方体标为危险目标，并从可搬运目标中排除。
4. 排除安全区，只在具有有效深度的可搬运物资中选择最近目标。
5. 将目标底部中心与人工标定的两条中心边界比较。
6. YOLO检测框中心位于标定区域内、相对车辆中轴角度绝对值不超过2°，并连续满足两帧后显示“已对准”；任一条件失效立即取消。

当前程序不会发送电机命令，也不会直接控制 PWM。

图像处理采用“最新帧”流水线：ROS图像回调只更新一个单帧缓存，独立线程执行
YOLO与对准逻辑，另一个线程负责网页JPEG压缩。处理速度短时落后时会主动丢弃
旧帧而不是积压，因此控制判断优先使用最新画面。深度回调不再等待YOLO和JPEG。

## 文件

- `ordinary_core_nearest_align_web.py`：识别、深度、目标选择、对准判断和网页服务。
- `start_ordinary_core_nearest_align.sh`：一键启动 StereoNet 和主程序，包含温度保护。
- `start_ordinary_core_two_stage.sh`：高速YOLO搜索与低速StereoNet深度之间自动切换的安全监督脚本。
- `start_vehicle_center_search_range_web.sh`：可选的原始左目搜索中心范围检查/调整工具。
- `ordinary_core_static_angle_web.py`：静止物块相对车身中轴角度、距离和横向偏移测试页面。
- `start_ordinary_core_static_angle.sh`：一键启动静止角度测试，默认端口8088。
- `vehicle_center_range_web.py`：在网页上通过四个任意控制点标定左右中心边界。
- `start_vehicle_center_range_web.sh`：启动中心范围标定工具。
- `camera_web.py`：ROS 图像订阅与网页 MJPEG 共用组件。
- `config/vehicle_center_range_config.example.json`：中心范围示例；不是实车标定结果。
- `config/vehicle_center_search_config_1280x1088.json`：已从实车标定页恢复的原始左目搜索中心范围。
- `models/README.md`：模型放置规则。

## RDK 部署

下面命令在 Windows PowerShell 执行，RDK 当前地址为 `10.62.87.204`：

```powershell
ssh sunrise@10.62.87.204 "mkdir -p /home/sunrise/gs132_web/models"

scp .\rdk_vision\materials_alignment\ordinary_core_nearest_align_web.py `
    .\rdk_vision\materials_alignment\start_ordinary_core_nearest_align.sh `
    .\rdk_vision\materials_alignment\start_ordinary_core_two_stage.sh `
    .\rdk_vision\materials_alignment\start_vehicle_center_search_range_web.sh `
    .\rdk_vision\materials_alignment\ordinary_core_static_angle_web.py `
    .\rdk_vision\materials_alignment\start_ordinary_core_static_angle.sh `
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

标定工具与正式对齐程序现在使用同一个
`/StereoNetNode/rectified_image`、同一组StereoNet启动参数和同样的180°旋转，
实际标定画面应显示为`640×352`。旧版在`1280×1088`原始左目画面上保存的点位
不能直接复用，升级后必须重新拖动四个点。若对齐程序已经启动，标定脚本会复用
现有StereoNet；保存配置后，对齐程序约0.25秒内自动重载，无需刷新网页或重启。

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
- 对准角度容差：`±2.0°`
- 检测框中心离开标定区域或角度超限：立即取消对准
- YOLO 分数阈值：`0.25`
- 温度停止阈值：`82 °C`
- 深度目标数量：最近 `1` 个
- 网页JPEG上限：`10 FPS`（`WEB_FPS`）

可临时覆盖参数，例如：

```bash
sudo env FPS=10.0 MAX_FPS=15 WEB_FPS=10 ALIGN_CONFIRM_FRAMES=2 ALIGN_ANGLE_DEG=2.0 SCORE=0.20 \
  ./start_ordinary_core_nearest_align.sh
```

`ALIGN_ANGLE_DEG`越小越严格。默认`2.0`表示目标相对车身中轴的原始角度必须位于`-2.0°～+2.0°`；检测框覆盖率仍会计算，但只供观察，不参与对准判定。

网页性能行分别显示完整感知处理耗时、BPU前向耗时、JPEG耗时和累计输入丢帧数。
`input_dropped`增加表示输入速度高于实际处理能力，但由于缓存深度固定为1，不会形成
持续增长的历史帧延迟。当前YOLO输入仍是StereoNet校正图，所以推理帧率不会超过
`/StereoNetNode/rectified_image`的实际发布帧率；提高`MAX_FPS`不能突破上游话题上限。
需要测试更高上游帧率时，应有人值守逐级尝试`FPS=15.0`、`FPS=20.0`并监控温度，
不要直接把模型裸性能测试的100～150 FPS当作整条双目流水线帧率。

## 启动静止物块角度测试

该测试复用相同YOLO模型、StereoNet深度和`vehicle_center_range_config.json`。角度以人工标定的车辆中轴线为`0°`，左侧为负、右侧为正；默认取最近5帧角度中值。

```bash
cd /home/sunrise/gs132_web
chmod +x start_ordinary_core_static_angle.sh
sudo ./start_ordinary_core_static_angle.sh
```

电脑浏览器打开：

```text
http://10.62.87.204:8088
```

页面显示最近物块的相对角度、直线距离、估算横向偏移和检测框区域覆盖率。可用`ANGLE_WINDOW`调整中值窗口，例如：

```bash
sudo env ANGLE_WINDOW=7 ./start_ordinary_core_static_angle.sh
```

该角度是基于当前校正画面、手工车辆中轴线和`fx`计算的静态视觉偏角，不是经过转台或全外参标定的绝对测角结果。

## 两阶段高速搜索与深度逼近

两阶段程序不会让StereoNet在搜索时持续占用BPU：

1. `SEARCH`：双目MIPI以30 FPS采集，程序直接订阅`/image_left_raw`，不再转换整张双目合帧。原始`1280×1088`左目保持相同视场和宽高比，再等比例缩为`640×544`执行YOLO、颜色判断和绘制。无深度时用最大的可搬运检测框作为最近目标候选；浅蓝危险物资和`safe_zone`不会成为目标。
2. 搜索目标连续两帧满足中心范围与角度条件后进入`SEARCH_ALIGNED_STOP_REQUIRED`。默认必须由电控确认底盘已经停车，程序才会释放MIPI相机。
3. `DEPTH`：启动StereoNet和低速YOLO，恢复真实深度、最近目标和逼近所需距离。
4. 深度阶段连续丢失目标默认8次轮询，或收到强制搜索请求后，进入`TARGET_LOST_STOP_REQUIRED`；再次确认停车后关闭StereoNet并返回搜索。

原始搜索画面是`1280×1088`，StereoNet校正画面是`640×352`，两者严禁共用中心线配置。原始左目已经完成过实车标定，不需要重新拖点；部署已恢复的配置：

```powershell
scp .\rdk_vision\materials_alignment\config\vehicle_center_search_config_1280x1088.json `
    sunrise@10.62.87.204:/home/sunrise/gs132_web/vehicle_center_search_config.json
```

该文件固定使用标定页图片中显示的归一化点位：`L1=(0.5383,0.0000)`、`L2=(0.0976,0.9064)`、`R1=(0.5282,0.0000)`、`R2=(0.4090,1.0000)`。它只用于旋转后的原始左目搜索画面。搜索处理图是原图的等比例缩放，因此归一化点位无需重新标定。

如需检查叠加位置，可选启动搜索坐标系标定页；正常部署无需重新标定：

```bash
cd /home/sunrise/gs132_web
chmod +x start_vehicle_center_search_range_web.sh
sudo ./start_vehicle_center_search_range_web.sh
```

浏览器打开`http://10.62.87.204:8089`检查两条边界是否覆盖原先标定范围。只有相机安装位置发生变化时才重新拖动保存。不要用现有深度配置覆盖它。

视觉单独测试时还没有电控停车确认，可显式关闭确认门槛：

```bash
cd /home/sunrise/gs132_web
chmod +x start_ordinary_core_two_stage.sh
sudo env REQUIRE_STOP_ACK=0 ./start_ordinary_core_two_stage.sh
```

网页仍使用`http://10.62.87.204:8086`。模式切换时相机和网页服务会暂时退出，StereoNet默认约需数秒启动；同一端口随后恢复，已加载页面的MJPEG画面会每秒尝试自动重连。若浏览器自身停止重试，再手动刷新一次。

正式联调必须使用默认`REQUIRE_STOP_ACK=1`。监督脚本把当前阶段写入：

```text
/tmp/ordinary_core_two_stage.phase
```

电控看到`SEARCH_ALIGNED_STOP_REQUIRED`或`TARGET_LOST_STOP_REQUIRED`后，应先发送可靠停车命令并验证停车，再创建一次性确认文件：

```bash
touch /tmp/ordinary_core_two_stage.stop_ack
```

该文件只是当前视觉联调门控，不是最终UART协议。需要强制从深度返回搜索时创建：

```bash
touch /tmp/ordinary_core_two_stage.force_search
```

搜索阶段默认`SEARCH_FX=469.1184764`只是按640到1280像素宽度进行的首阶缩放，足够用于中心范围与近零角度判定，但不能视为已完成绝对角度外参标定。

## 停止与故障处理

- 正常停止：在启动终端按 `Ctrl+C`。
- 若提示相机或 StereoNet 已运行，先停止此前启动的视觉程序，不要并行抢占 MIPI 主机。
- 中心范围标定工具可以复用由本对齐程序启动的StereoNet；但不能复用仅启动了原始`mipi_cam`的旧采集进程。
- 网页无画面时，先确认启动终端仍持续收到相机帧，再检查 `8086` 端口和电脑到 RDK 的网络。
- 温度达到默认 `82 °C` 时，启动脚本会终止主程序和 StereoNet。
- 对准提醒尚未接入电控；实车联调前必须先定义并验证协议、超时和停车策略。

## 后续电控接口边界

后续可把 `alignment.json` 中的 `state/message` 或程序内部对准状态映射为协议化事件，但不得直接把网页状态等同于电机执行命令。正式联调必须满足：

1. RDK 输出带版本、序号和 CRC 的协议帧。
2. STM32 对通信和运动命令分别设置超时。
3. 视觉目标丢失或进程退出时，STM32 自动停车。
4. STM32 保留速度限幅、急停和故障锁止的最终控制权。
