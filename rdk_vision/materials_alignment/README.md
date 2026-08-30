# 最近物资识别与中心范围对准

## 功能

该程序在 RDK X5 3.4.1 上完成以下处理：

1. 通过 132GS 双目相机和 StereoNet 获取左目图像及深度。
2. 使用四类别 YOLOv5 BPU 模型识别普通物资、核心物资、伤员和安全区。
3. 使用 HSV 颜色规则把浅蓝色正方体标为危险目标，并从可搬运目标中排除。
4. 排除安全区，只在具有有效深度的可搬运物资中选择最近目标。
5. 将目标底部中心与人工标定的两条中心边界比较。
6. YOLO检测框中心位于标定区域内、相对车辆中轴角度绝对值不超过2°且框内覆盖率达到90%，并连续满足两帧后显示“已对准”；任一条件失效立即取消。
7. 将安全区作为独立只读感知结果输出；默认同一检测框连续满足3帧、相邻帧IoU不低于0.30后才标记为稳定，并允许最多5个推理帧的短时漏检保持。

当前视觉程序不会发送电机命令，也不会直接控制PWM；它在`alignment.json`增加观测序号、单调时钟时间戳和停距，由独立的`rdk_control/modes/materials_approach.py`通过统一网关发送语义动作。

### 安全区只读接口

浏览器或上层状态机读取`http://10.62.87.204:8086/safe-zone.json`。`state`取值为`waiting`、`absent`、`candidate`、`stable`或`held`；消费者必须同时检查`stable=true`和时间戳新鲜度。`held`只表示当前帧漏检但尚在短时保持窗口，不能冒充当前帧识别。

正式场地按机器人面对安全区入口时的相机视角，当前冻结为左半区物资、右半区伤员。由于斜视透视，检测框水平中点不能作为真实隔板；接口固定输出`partition_method=projective_geometry_required`和`partition_configured=false`，在安全区四角/隔板透视几何完成前不得据此自动投放。

图像处理采用“最新帧”流水线：ROS图像回调只更新一个单帧缓存，独立线程执行
YOLO与对准逻辑，另一个线程负责网页JPEG压缩。处理速度短时落后时会主动丢弃
旧帧而不是积压，因此控制判断优先使用最新画面。深度回调不再等待YOLO和JPEG。

## 文件

- `ordinary_core_nearest_align_web.py`：识别、深度、目标选择、对准判断和网页服务。
- `start_ordinary_core_nearest_align.sh`：一键启动 StereoNet 和主程序，包含温度保护。
- `continuous_target_selector.py`：连续深度模式按有效相机直线距离排序的纯函数。
- `start_ordinary_core_continuous_stereo.sh`：StereoNet、YOLO和OpenCV全程开启的纯视觉入口。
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
    .\rdk_vision\materials_alignment\continuous_target_selector.py `
    .\rdk_vision\materials_alignment\start_ordinary_core_continuous_stereo.sh `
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

1. `SEARCH`：双目MIPI以30 FPS采集，只运行相机、YOLO和中心线判断，不启动StereoNet。程序直接在NV12的Y/UV平面完成180°旋转、缩放和YOLO补边，避免`1280×1088 NV12→BGR→NV12`往返转换；只把`640×544`小图转成BGR供低帧率网页显示。
2. 搜索阶段不测距、不做HSV颜色复核、不维护距离历史，也不寻找“最近目标”。`safe_zone`类别直接排除；其余物资检测框中优先锁定横向最接近车身中轴线的一个，后续帧用框重叠保持锁定。由于模型没有独立的浅蓝危险物类别，危险方块在SEARCH中可能暂作候选，必须在后续确认阶段排除。
3. 锁定目标的检测框中心连续两帧进入标定中心范围后进入`SEARCH_ALIGNED_STOP_REQUIRED`；SEARCH不再叠加额外角度门槛。默认必须由电控确认底盘已经停车，程序才会释放MIPI相机。
4. `DEPTH`：此时才启动StereoNet和低速YOLO，执行颜色/深度确认和逼近所需距离测量。
5. 深度阶段连续丢失目标默认8次轮询，或收到强制搜索请求后，进入`TARGET_LOST_STOP_REQUIRED`；再次确认停车后关闭StereoNet并返回搜索。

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

SEARCH默认推理上限为30 FPS，网页只编码5 FPS、JPEG质量70，并把NMS最终候选限制为12个，以优先保障对准判断。网页帧率低不代表YOLO推理帧率低，应以页面中的“推理 FPS / 处理耗时”或`alignment.json`为准。需要测纯推理上限时可用`SEARCH_WEB_FPS=-1`完全关闭JPEG编码；`SEARCH_WEB_FPS=0`表示不限速编码，不要用于性能测试。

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

搜索处理图宽度为640像素，默认`SEARCH_FX=234.5592382`与该处理宽度对应，足够用于中心范围与近零角度诊断，但不能视为已完成相机到车体的绝对角度外参标定。

## 连续StereoNet + YOLO + OpenCV纯视觉模式

`start_ordinary_core_continuous_stereo.sh`是与20 FPS触发式方案并存的第二套启动入口，复用同一个主程序和标定参数，不覆盖触发式版本，也不连接电控：

1. StereoNet以默认10 FPS持续输出校正左图和深度图。
2. 每帧运行YOLO，并对每个YOLO候选框持续执行OpenCV HSV颜色确认。
3. 绿色普通物资、黑色核心物资和橙色伤员属于可拾取候选；浅蓝危险物与`safe_zone`只显示，颜色不符合的框保持待确认但不参与最近目标排序。
4. 只保留具有新鲜、有限且有效StereoNet深度的可拾取候选，按相机直线距离`R`从近到远排序；第1名是当前目标，默认网页同时列出最近3个候选距离。
5. 对第1名持续计算目标中心与标定车体中轴在同一高度处的像素偏差和水平角度；目标不必先进入中心范围才能被选中或测距。
6. 所有输入队列仍为最新帧容量1，处理不足10 FPS时丢弃旧帧，不积压历史画面。

这套模式用实时距离和角度换取较低帧率。默认上游为10 FPS，但StereoNet、YOLO和HSV同时运行后的实际帧率必须以网页实测为准，不能保证固定达到10 FPS。

### PowerShell上传

```powershell
scp `
  .\rdk_vision\materials_alignment\ordinary_core_nearest_align_web.py `
  .\rdk_vision\materials_alignment\continuous_target_selector.py `
  .\rdk_vision\materials_alignment\start_ordinary_core_nearest_align.sh `
  .\rdk_vision\materials_alignment\start_ordinary_core_continuous_stereo.sh `
  sunrise@10.62.87.204:/home/sunrise/gs132_web/
```

必须保留RDK上已经按StereoNet校正画面标定的：

```text
/home/sunrise/gs132_web/vehicle_center_range_config.json
```

### MobaXterm启动

```bash
cd /home/sunrise/gs132_web
sed -i 's/\r$//' \
  start_ordinary_core_nearest_align.sh \
  start_ordinary_core_continuous_stereo.sh
chmod +x \
  start_ordinary_core_nearest_align.sh \
  start_ordinary_core_continuous_stereo.sh

python3 -m py_compile \
  ordinary_core_nearest_align_web.py \
  continuous_target_selector.py
bash -n start_ordinary_core_nearest_align.sh
bash -n start_ordinary_core_continuous_stereo.sh

sudo ./start_ordinary_core_continuous_stereo.sh
```

浏览器打开`http://10.62.87.204:8086`。默认等价参数为：

```bash
sudo env FPS=10.0 MAX_FPS=12 WEB_FPS=10 DEPTH_TARGETS=3 \
  ./start_ordinary_core_continuous_stereo.sh
```

第二个MobaXterm会话可持续查看最近目标状态：

```bash
watch -n 0.5 'curl -s http://127.0.0.1:8086/alignment.json'
```

重点字段：`name`、`range`、`z`、`raw_angle_deg`、`error_px`、`aligned`、`fps`、`depth_samples`。其中`range`是相机到目标的三维直线距离，`z`是相机前向深度；控制逼近距离前仍需标定相机到车头套框的纵向安装偏移。

检查StereoNet图像、深度频率和进程：

```bash
source /opt/tros/humble/setup.bash
ros2 topic hz /StereoNetNode/rectified_image
ros2 topic hz /StereoNetNode/stereonet_depth
pgrep -af 'mipi_cam|stereonet|ordinary_core_nearest'
```

正常停止时在启动终端按`Ctrl+C`，等待StereoNet、YOLO网页和MIPI一起退出。该模式不会发送UART命令或驱动车轮。

## 纯视觉触发式深度（MIPI常驻）

`start_ordinary_core_triggered_depth.sh`用于当前纯视觉验证，不连接电控，也不发送任何运动指令。它与旧两阶段脚本的关键区别是：

1. `mipi_cam`只在脚本启动时创建一次，SEARCH/DEPTH切换不停止、不重启相机。
2. StereoNet进程预先加载，但SEARCH阶段订阅的是独立门控话题，没有图像输入，因此不会持续执行深度推理。
3. SEARCH的8086网页、ROS订阅和模型全程常驻。目标连续两帧进入中心范围后，只暂停YOLO/BPU前向；原始NV12预览仍按网页帧率刷新，因此浏览器不会断流或重新连接。
4. DEPTH确认节点常驻内部端口8087等待数据；仅在门控打开时取得默认6帧、5 FPS的短突发。取得3个独立且稳定的距离样本后立即恢复SEARCH推理。浅蓝危险物资会写入`hazard_rejected`结果并返回SEARCH。
5. 为防止同一居中物资反复触发，恢复SEARCH后必须先连续3次观察到目标离开中心范围，才重新布防。

SEARCH内部再分成两个子阶段，以兼顾颜色可靠性和对准帧率：

- `acquire_color`：使用YOLO候选框，并只在每个小框内部执行HSV颜色确认。浅蓝框显示为危险但绝不锁定；绿色、黑色和橙色框才允许锁定。橙色伤员在该阶段可使用默认`0.12`的较低YOLO分数，但必须由橙色HSV确认。
- `track_align`：锁定后停止HSV颜色判断，忽略YOLO后续类别抖动，只用检测框IoU跟踪同一物资并执行中心线判断。中心线两次有效确认之间默认允许1帧YOLO掉框；掉框帧本身不算对准。连续丢框默认3帧后解除锁定，返回`acquire_color`。

SEARCH确认对准后会把`aligned=true`锁存默认0.6秒，避免20 FPS推理产生的短事件被200 ms监督轮询错过。锁存只用于可靠传递“曾经进入中心线、应立即停车”的事件，不把缺失帧当成新的几何测量；StereoNet仍需在停车后重新确认目标和距离。

因此危险物资不会因为YOLO暂时报成普通物资而进入对准；伤员即使类别分数偏低，也可能通过“低分YOLO框+橙色确认”被锁定。但如果模型完全没有输出任何伤员框，颜色阈值无法凭空提供后续YOLO跟踪框，仍需补充训练集或保留颜色跟踪模式。

### 新版文件部署（Windows PowerShell）

下面命令从仓库根目录执行。新版需要同时部署6个文件，不能只上传主Python文件：

```powershell
scp `
  .\rdk_vision\materials_alignment\ordinary_core_nearest_align_web.py `
  .\rdk_vision\materials_alignment\continuous_target_selector.py `
  .\rdk_vision\materials_alignment\search_nv12.py `
  .\rdk_vision\materials_alignment\stereo_frame_gate.py `
  .\rdk_vision\materials_alignment\depth_snapshot_client.py `
  .\rdk_vision\materials_alignment\start_ordinary_core_triggered_depth.sh `
  sunrise@10.62.87.204:/home/sunrise/gs132_web/
```

首次部署搜索中心配置时，把仓库内恢复的配置改名上传：

```powershell
scp `
  .\rdk_vision\materials_alignment\config\vehicle_center_search_config_1280x1088.json `
  sunrise@10.62.87.204:/home/sunrise/gs132_web/vehicle_center_search_config.json
```

不要用示例文件覆盖RDK上已经实车标定的`vehicle_center_range_config.json`。模型也不纳入Git，RDK必须保留：

```text
/home/sunrise/gs132_web/models/competition_four_classes_yolov5s_v1_640x640_nv12.bin
```

### MobaXterm启动

在第一个MobaXterm会话中执行：

```bash
cd /home/sunrise/gs132_web
sed -i 's/\r$//' start_ordinary_core_triggered_depth.sh
chmod +x start_ordinary_core_triggered_depth.sh

python3 -m py_compile \
  ordinary_core_nearest_align_web.py continuous_target_selector.py search_nv12.py \
  stereo_frame_gate.py depth_snapshot_client.py
bash -n start_ordinary_core_triggered_depth.sh

sudo ./start_ordinary_core_triggered_depth.sh
```

启动成功应依次看到`SEARCH application HTTP endpoint is ready`、
`DEPTH confirmation application HTTP endpoint is ready`和`PHASE: SEARCH`。
浏览器打开`http://10.62.87.204:8086`。

### MobaXterm运行时调试

保持第一个会话运行，在第二个MobaXterm会话中执行以下命令。查看当前阶段和最近深度结果：

```bash
cat /tmp/ordinary_core_triggered_depth.phase
cat /tmp/ordinary_core_triggered_depth.result.json
```

持续观察SEARCH锁定、中心偏差、有效半宽和触发状态：

```bash
watch -n 0.5 'curl -s http://127.0.0.1:8086/alignment.json'
```

其中`abs(error_px) <= tolerance_px`或`corridor_distance_px >= 0`表示当前目标中心位于有效范围内；还需满足连续确认帧数才会得到`aligned=true`。

检查常驻进程、监听端口和相机输入频率：

```bash
pgrep -af 'mipi_cam|stereonet|ordinary_core_nearest|stereo_frame_gate'
sudo ss -ltnp | grep -E ':8086|:8087'
source /opt/tros/humble/setup.bash
ros2 topic hz /image_combine_raw
```

检查无风扇RDK温度：

```bash
watch -n 2 'cat /sys/class/hwmon/hwmon0/temp1_input /sys/class/hwmon/hwmon0/temp2_input /sys/class/hwmon/hwmon0/temp3_input 2>/dev/null'
```

数值单位为毫摄氏度，例如`65000`表示约65°C。脚本默认达到`82000`时统一停止。

最新一次深度快照写入：

```text
/tmp/ordinary_core_triggered_depth.result.json
```

正常结果包含`status=confirmed`、`range_m`、`spread_m`和`samples`，并会显示在8086页面的距离表中；无法在限定时间取得稳定深度时为`timeout`。当前阶段文件为：

```text
/tmp/ordinary_core_triggered_depth.phase
```

可以用环境变量调整短突发，但不建议在无风扇RDK上盲目增加帧数或频率：

```bash
sudo env STEREO_GATE_FRAMES=6 STEREO_GATE_FPS=5 \
  DEPTH_REQUIRED_SAMPLES=3 TEMP_STOP_MILLIC=82000 \
  ./start_ordinary_core_triggered_depth.sh
```

颜色获取和锁定参数可单独调整：

```bash
sudo env SEARCH_ACQUIRE_SCORE=0.12 SEARCH_LOCK_IOU=0.15 \
  SEARCH_LOCK_LOST_FRAMES=3 SEARCH_ALIGN_GAP_FRAMES=1 \
  SEARCH_ALIGN_LATCH_SEC=0.6 ./start_ordinary_core_triggered_depth.sh
```

广角原图顶部的标定中心范围过窄时，可只为远端增加一个逐渐衰减的最小半宽：

```bash
sudo env SEARCH_FAR_END_Y_RATIO=0.30 SEARCH_FAR_MIN_HALF_WIDTH_PX=12 \
  ./start_ordinary_core_triggered_depth.sh
```

默认只补偿处理画面顶部30%的区域：最顶部半宽至少12像素，向下逐渐衰减为0，
中近距离仍使用原标定边界。该参数只影响SEARCH中心线判定，不改变StereoNet深度坐标。
启动脚本会等待SEARCH和内部DEPTH网页状态端点真正就绪后才进入监督循环；若任一常驻
进程退出，会打印具体PID名称后统一安全停止，避免在BPU模型仍加载时误判节点已启动。

调试远端宽度时在启动终端按`Ctrl+C`，等待`PHASE: STOPPED`后再用新参数启动；不要连续快速杀死和重启`mipi_cam`。建议按`0、8、12、16`逐级测试：

```bash
sudo env SEARCH_FAR_END_Y_RATIO=0.30 SEARCH_FAR_MIN_HALF_WIDTH_PX=8 \
  ./start_ordinary_core_triggered_depth.sh
```

`0`关闭额外补偿；数值单位是640像素宽SEARCH处理画面中的半宽。网页绘制的边界仍是原始标定线，补偿后的实际判定宽度以`alignment.json`中的`tolerance_px`和`corridor_distance_px`为准。

这是“StereoNet模型常驻、图像按需触发”，不是反复启动StereoNet进程。SEARCH网页和DEPTH确认节点也不在每次触发时重建。这样既避免快速释放/重新占用MIPI，也消除8086网页断流；深度突发期间页面会明确显示“推理暂停”，但原始相机预览继续刷新。首次上板仍须验证当前安装包是否接受外部`/stereo_trigger_input`以及校正图话题名称；若不兼容，脚本会超时写结果并保持同一个MIPI进程，不会用快速重启掩盖故障。

## 停止与故障处理

- 正常停止：在启动终端按 `Ctrl+C`。
- 必须等待终端输出`PHASE: STOPPED`，再用`pgrep`确认没有残留进程；不要把SSH断开当作正常停止。
- 触发式深度脚本只有在整体退出时才停止MIPI；不要在另一个终端单独杀死相机后继续等待它自动恢复，因为脚本刻意禁止快速重启。
- 若出现`Resident process stopped unexpectedly`，保留该行及其前后至少30行日志；它会指出最先退出的是相机、StereoNet、SEARCH还是DEPTH节点。
- 若提示相机或 StereoNet 已运行，先停止此前启动的视觉程序，不要并行抢占 MIPI 主机。
- 中心范围标定工具可以复用由本对齐程序启动的StereoNet；但不能复用仅启动了原始`mipi_cam`的旧采集进程。
- 网页无画面时，先确认启动终端仍持续收到相机帧，再检查 `8086` 端口和电脑到 RDK 的网络。
- 温度达到默认 `82 °C` 时，启动脚本会终止主程序和 StereoNet。
- 已加入有人值守的单次对准/接近控制层，但尚未完成架空和落地整套实车验收；异常时先执行`sudo robot-mode stop`，必要时立即切断电机主电源。

## 电控接口边界

`materials_approach.py`读取`alignment.json`，但不会把网页状态直接等同于电机执行命令。没有新鲜有效目标时，视觉与控制器均显式处于`searching`，底盘保持取消/零速；发现目标后必须检查观测序号、单调时间戳、控制链路就绪状态和停车确认，再通过统一网关发送速度、转向或正向距离语义动作。正式联调必须满足：

1. RDK通过正式USB CDC V1链路输出带版本、序号和CRC的协议帧；UART4只作必要时回退。
2. STM32 对通信和运动命令分别设置超时。
3. 视觉目标丢失或进程退出时，STM32 自动停车。
4. STM32 保留速度限幅、急停和故障锁止的最终控制权。
