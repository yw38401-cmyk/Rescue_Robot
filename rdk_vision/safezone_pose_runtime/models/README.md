# 安全区 Pose 模型

模型二进制文件不纳入 Git。部署时把以下文件单独复制到本目录：

```text
safezone_pose_far_aware_v2_640x640_nv12.bin
```

该文件必须使用与目标 RDK X5 DNN Runtime 匹配的工具链转换。部署后可检查：

```bash
hrt_model_exec model_info \
  --model_file models/safezone_pose_far_aware_v2_640x640_nv12.bin
```

程序预期一个 Pose 输出，逻辑内容为 `4` 个框字段、`1` 个目标分数以及 `6 × 3` 个关键点字段，共 `23` 个通道。
