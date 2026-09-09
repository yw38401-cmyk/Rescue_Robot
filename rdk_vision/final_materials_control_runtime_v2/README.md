# GS130W按阶段切换视觉 v2

独立候选版，旧v1及旧常驻双目程序保留。尚未部署RDK或通过实车验收。

## 工作流程

1. SEARCH只开启左目：`device_mode=single`、`channel=2`、`/image_raw`。
   YOLO处理不限速，网页默认5 FPS；没有右目采集，也不向StereoNet提供图像。
2. 对准后沿用主控三帧真实零轮速停车握手，并重新读取新鲜目标身份。
3. 暂停SEARCH推理，停止旧相机PID；退出失败禁止启动第二个相机进程。
4. 开启双目，要求3个不同时间戳的新NV12帧；随后仅转发有界双目突发测深。
5. 测深结果先保存在私有临时文件。恢复左目，并等待至少2帧新的YOLO处理完成，
   才原子发布结果给现有主控；后续仍使用原`DISTANCE_CMD`。

双目突发默认转发3帧，与深度确认所需3个独立样本一致。2026-09-09实车曾在
3样本深度已经确认后继续等待第4～6帧，耗尽切换预算并错误返回
`pipeline_error`；现不再等待不会参与结果的额外帧。三个帧仍必须全部晚于本次
双目启动时间、时间戳互异且通过尺寸/格式检查，深度身份和离散度门槛不变。

YOLO/网页进程常驻；相机进程在模式间重启。StereoNet和DEPTH模型预加载常驻，
SEARCH不向它们送帧，不代表它们不占内存。切换期间网页保留最后一张图，状态
明确提示切换/测深，不伪造观测时间或序号。返回左目会清除旧对准锁存并重新检测。

## 边界与依赖

- 依赖相邻的`final_materials_control_runtime_v1`和其`search_performance.py`、
  `final_materials_rdk_runtime_v1/models`模型，以及`BASE_RUNTIME_DIR`（默认
  `/home/sunrise/gs132_web`）中的既有视觉基础模块、标定和快照程序。
- 本版直接启动`ros2 pkg prefix mipi_cam`所指包内的`lib/mipi_cam/mipi_cam`，
  保存实际进程PID。不存在该可执行文件时拒绝启动，不回退到不明确的相机进程。
- 默认`SEARCH_CAMERA_FPS=30.0`和`DEPTH_CAMERA_FPS=30.0`；SEARCH处理上限
  `SEARCH_MAX_FPS=0`表示不限速，不代表相机硬件不限速。更高相机FPS须驱动验证。
- 相机图像必须使用`frame_ts_type=realtime`，时间戳晚于本次启动时刻且不老于
  0.5秒；重复、旧帧、错误尺寸/格式和短数据帧被拒绝。支持现有1280×1088及
  旋转后的1088×1280单目几何，双目为对应上下拼接图。
- 主控原有15秒测深等待、视觉10秒身份锁有效期不延长。本版在14秒内才允许
  放行结果，并为恢复左目预留预算；超时/缺帧/危险/退出失败均不发布成功结果。
  TODO：实测MIPI退出/启动、ROS发现、StereoNet耗时是否满足该预算。
- 不自动反复重启故障相机。systemd设`Restart=no`，失败需要检查后手动重启。
- 与v1、旧视觉及独立单目演示程序不能同时占用MIPI或8086端口。
- 保留原目标离开后重新布防行为；本版不重写车辆任务状态机、目标类别策略、
  底盘/舵机、协议、引脚、定时器、DMA或中断配置。

## 停车验证与运行

先停止车辆，再停止旧视觉；完成上述目录部署后，以前台启动便于观察错误：

```bash
sudo robot-mode stop
sudo systemctl stop rescue-triggered-depth-verify.service rescue-final-materials-vision.service
cd /home/sunrise/final_materials_control_runtime_v2
sudo bash start_final_materials_control_vision.sh
```

需要常驻服务时使用本目录`rescue-final-materials-switching-vision.service`。
本版不会替用户安装、启用服务或修改旧快捷命令。每轮停止车辆仍用
`sudo robot-mode stop`，不会关闭独立视觉服务。

验收顺序：

1. 车辆保持停止，确认只有一个MIPI进程且参数为single/channel2，没有右目图像
   持续发布；无控制器停车确认时，视觉不得自行切换双目。
2. 移动物块检查四类别、中心区域90%/两帧确认及移出后的SEARCH显示。
   用v1目录的`measure_search_fps.py --seconds 60`测预热后的持续处理FPS和温度。
3. 架空车轮、机构避开人员，由真实主控产生停车确认；禁止手工创建ready文件
   冒充零轮速。观察single→dual→single、切换耗时和新帧日志，确认模型进程不重载。
4. 注入相机无图、旧帧、退出失败或控制停止，确认不会发布confirmed结果或开始逼近。
5. 完成静止/架空验证后，再有人值守验证一次原测深→距离接近流程；记录总耗时、
   深度身份、最终停车状态。未通过此项不得作为比赛版本。

异常立即`sudo robot-mode stop`；前台视觉用Ctrl+C，服务用
`sudo systemctl stop rescue-final-materials-switching-vision.service`。
软件停止无效时切断总电源。视觉程序不直接发送电机命令，不能代替物理安全措施。
