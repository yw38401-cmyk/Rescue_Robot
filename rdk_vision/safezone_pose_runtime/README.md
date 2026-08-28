# 安全区检测与六关键点 Pose 运行程序

本目录提供 RDK X5 上独立运行的安全区视觉程序。它不识别物资，也不发送电机命令。

模型输出包含：

- 一个安全区检测框；
- 六个语义关键点：`material_near`、`casualty_near`、`casualty_far`、`material_far`、`divider_near`、`divider_far`；
- 关键点可信时连接左右两个放置区域；远景关键点不可靠时只显示安全区检测框，不猜测区域形状。

程序兼容 RDK Runtime 返回的 `(1, 23, 8400)` 和 `(1, 23, 8400, 1)` 两种 Pose 输出包装形式。

## 文件

- `safezone_pose_camera_web.py`：BPU Pose 推理、后处理、关键点和区域绘制、MJPEG 网页。
- `camera_web.py`：ROS 图像转换和网页帧缓存。
- `start_safezone_pose_camera.sh`：132GS 双目相机和安全区程序启动脚本。
- `models/README.md`：不纳入 Git 的模型放置说明。

## 部署

模型不纳入 Git。先把本目录上传到 RDK，再把匹配 RDK X5 工具链的模型单独放到：

```text
/home/sunrise/safezone_pose_runtime/models/safezone_pose_far_aware_v2_640x640_nv12.bin
```

在 RDK 终端执行：

```bash
cd /home/sunrise/safezone_pose_runtime
sed -i 's/\r$//' start_safezone_pose_camera.sh
chmod +x start_safezone_pose_camera.sh

python3 -m py_compile camera_web.py safezone_pose_camera_web.py
bash -n start_safezone_pose_camera.sh

sudo env PORT=8089 EYE=left SCORE=0.20 KEYPOINT_SCORE=0.50 \
  bash ./start_safezone_pose_camera.sh
```

浏览器打开 `http://<RDK-IP>:8089`。

## 主要参数

- `SCORE`：安全区检测框阈值，默认 `0.20`。
- `KEYPOINT_SCORE`：关键点可见阈值，默认 `0.50`。
- `MIN_VISIBLE`：进入关键点区域绘制模式所需的最少可见点数，默认 `4`。
- `MAX_FPS`：最大推理帧率，默认 `15`。
- `EYE`：`left`、`right` 或 `both`。
- `PORT`：网页端口，默认 `8089`。

程序还要求两个隔板关键点都达到阈值才绘制左右区域，以避免远景错误连线。

## 检查和停止

启动后终端中的 `received` 和 `completed` 应持续增加。若出现 `unexpected Pose output shape`，应先记录完整输出形状，不要猜测关键点布局。

前台运行时按 `Ctrl+C`。若终端异常断开，可执行：

```bash
sudo pkill -f safezone_pose_camera_web.py
sudo pkill -x mipi_cam
```

该程序只提供感知结果。后续接入运动控制时必须经过 `rdk_control` 网关，并保留 STM32 通信看门狗、命令超时和故障停车。
