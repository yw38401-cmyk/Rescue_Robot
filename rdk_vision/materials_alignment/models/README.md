# 模型文件

模型二进制文件不提交到 Git 仓库。

默认启动脚本需要：

```text
/home/sunrise/gs132_web/models/competition_four_classes_yolov5s_v1_640x640_nv12.bin
```

该模型应由与 RDK X5 3.4.1 运行时兼容的工具链转换，并在 RDK 上先使用下面命令检查：

```bash
hrt_model_exec model_info \
  --model_file=/home/sunrise/gs132_web/models/competition_four_classes_yolov5s_v1_640x640_nv12.bin
```

如需使用其他路径，可在启动时通过 `MODEL=/absolute/path/model.bin` 覆盖。
