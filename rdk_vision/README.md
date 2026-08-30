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
MIPI相机和网页常驻，SEARCH使用YOLO+HSV获取目标后转为高速YOLO跟踪，目标进入中心范围时只向StereoNet门控输入短突发图像测距。完整部署、诊断和停止方法见
[`materials_alignment/README.md`](materials_alignment/README.md#纯视觉触发式深度mipi常驻)。

需要持续读取最近可拾取物资的真实双目距离和中轴角度时，可改用
[`materials_alignment/start_ordinary_core_continuous_stereo.sh`](materials_alignment/start_ordinary_core_continuous_stereo.sh)。该入口让StereoNet、YOLO和OpenCV HSV始终运行，目标上游约10 FPS，实际帧率取决于RDK负载；该入口同样不直接产生电机PWM。

已接入与尚未完成：
- 当前双目相机的完整标定、长期稳定性和最终装车中心范围冻结。
- 伤员及其他赛项目标的完整识别覆盖。
- 安全区、边界、障碍和对手机器人感知。
- 已加入最近物资单次对准/接近的RDK语义控制层；尚未完成架空与落地实车联调。
- 上层任务选择与局部运动规划。
- 单次接近通过`rdk_control/gateway_client.py`发送速度、距离和取消语义动作；舵机、急停及完整任务编排不属于本次闭环。
- 任务状态、目标优先级、路线和遥控/自主切换均保留在RDK，不写入STM32模式宏。

- RDK 与 STM32 的正式 USB CDC V1 指令联调；UART4只作必要时的回退链路。
- 安全区内部区域判断、边界与对手机器人避障。
- 完整搜索、接近、套取、转运和释放任务状态机。

安全边界：

- 本目录程序只做感知和上层状态输出，不直接产生电机 PWM。
- 对准结果同时提供观测序号、单调时钟时间戳和现有停距，供`rdk_control/modes/materials_approach.py`读取；视觉结果本身仍不是运动许可。
- 后续接入 STM32 时必须遵守 [`../docs/protocol.md`](../docs/protocol.md)，并保留 STM32 通信看门狗、运动命令超时和故障停车。
- 首次联调必须架空车轮并由人员控制物理总电源。
- 视觉和任务进程不得直接打开正式USB CDC设备或回退用`/dev/ttyS1`；只有`rdk_control/robot_gateway.py`拥有控制链路。
- 视觉丢失、进程异常或串口失联时应停止发送运动指令；STM32仍必须依靠自己的看门狗停车。
- 当前接近流程只允许有人值守、先架空后落地逐级验证，不得直接进行无人看护的落地运动。
