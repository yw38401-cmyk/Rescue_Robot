# RDK X5 四种物资识别运行包 v2

本程序继续使用现有四类别 YOLOv5 `.bin` 产生候选框，但只处理物资：

- 绿色：`ordinary_green_cube`
- 黑色：`core_black_triangular_pyramid`
- 浅蓝色：`DANGER_lightblue_cube`
- 橙色：`casualty_orange_cuboid`

后处理先忽略 `safe_zone` 输出，再对其余候选框执行跨类别 NMS，最后根据框内 HSV 颜色确定物资语义。同一物体不会再同时保留普通物资框和伤员框。安全区应运行独立 Pose 程序。

## 上传

从 Windows PowerShell 上传整个目录后，在 RDK 上启动：

```bash
cd /home/sunrise/competition_materials_rdk_runtime_v2

chmod +x start_competition_materials_yolov5_camera.sh

sudo env \
PORT=8088 \
EYE=left \
SCORE=0.25 \
NMS=0.45 \
bash ./start_competition_materials_yolov5_camera.sh
```

浏览器打开 `http://<RDK-IP>:8088`。

画面顶部计数含义：`O` 普通、`C` 核心、`D` 危险、`H` 伤员、`U` 颜色未确认。

每个框下方会显示 `HSV G/B/K/O` 比例。若实际相机颜色导致类别进入 `U`，应根据该比例微调程序开头的 HSV 阈值，不应修改模型输出类别顺序。
