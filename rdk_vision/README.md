# RDK X5 视觉与上层任务工程

本目录开始收录已经在 RDK X5 3.4.1、132GS 双目相机和 BPU YOLOv5 模型上调试的视觉程序。

当前实现：
当前整车完成度和推荐开发顺序见`../docs/current_development_status.md`。本目录的自主策略必须作为`../rdk_control/`的模式客户端运行；在统一STM32执行器、关键安全保护和视觉闭环完成前，不直接开放无人看护实车运动。
- 物资和安全区视觉判断。
- [`materials_alignment/`](materials_alignment/)：比赛物资识别、StereoNet 深度、最近可搬运目标选择，以及车辆中心范围对准提醒。
- [`safezone_pose_runtime/`](safezone_pose_runtime/)：独立安全区检测、六个语义关键点和左右放置区域可视化；远景关键点不足时只显示检测框。
- 同目录提供车辆中心范围的网页标定工具。
- 网页实时显示识别画面、处理帧率、处理耗时、目标深度和对准状态。

当前纯视觉调试推荐入口是
[`materials_alignment/start_ordinary_core_triggered_depth.sh`](materials_alignment/start_ordinary_core_triggered_depth.sh)：
MIPI相机和网页常驻，SEARCH使用YOLO+HSV获取目标后转为高速YOLO跟踪，目标进入中心范围时只向StereoNet门控输入短突发图像测距，不连接电控。RDK端启动命令为：

```bash
cd /home/sunrise/gs132_web
sudo ./start_ordinary_core_triggered_depth.sh
```

完整的PowerShell部署、MobaXterm启动、双终端诊断、远端中心宽度参数和安全停止方法见
[`materials_alignment/README.md`](materials_alignment/README.md#纯视觉触发式深度mipi常驻)。

需要持续读取最近可拾取物资的真实双目距离和中轴角度时，可改用
[`materials_alignment/start_ordinary_core_continuous_stereo.sh`](materials_alignment/start_ordinary_core_continuous_stereo.sh)。该入口让StereoNet、YOLO和OpenCV HSV始终运行，目标上游约10 FPS，实际帧率取决于RDK负载；它同样只做视觉，不连接电控。详细说明见
[`materials_alignment/README.md`](materials_alignment/README.md#连续stereonet--yolo--opencv纯视觉模式)。

尚未实现：
- 伤员及其他赛项目标的完整识别覆盖。
- 比赛场地边界感知。
- 目标到STM32语义动作的正式联调。
- 上层任务选择与局部运动规划。
- 通过`rdk_control/gateway_client.py`发送速度、距离、舵机、取消和急停等语义动作。
- 任务状态、目标优先级、路线和遥控/自主切换均保留在RDK，不写入STM32模式宏。
- RDK 与 STM32 的正式 UART4 V1 指令联调。
- 完整搜索、接近、套取、转运和释放任务状态机。

安全边界：

- 本目录程序只做感知和上层状态输出，不直接产生电机 PWM。
- 当前对准结果仅通过网页和日志展示，不能直接视为运动许可。
- 后续接入 STM32 时必须遵守 [`../docs/protocol.md`](../docs/protocol.md)，并保留 STM32 通信看门狗、运动命令超时和故障停车。
- 首次联调必须架空车轮并由人员控制物理总电源。
- 视觉和任务进程不得直接打开`/dev/ttyS1`；只有`rdk_control/robot_gateway.py`拥有UART4。
- 视觉丢失、进程异常或串口失联时应停止发送运动指令；STM32仍必须依靠自己的看门狗停车。
- 正式实现前先建立离线数据和协议测试，不得直接进行无人看护的落地运动。
