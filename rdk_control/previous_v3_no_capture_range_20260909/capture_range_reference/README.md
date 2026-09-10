# 套取范围参考文件说明

本目录是后加的参考资料，不属于提交 `5ddf459` 的历史 v3，也没有被历史程序导入。
按用户确认，`vehicle_capture_range_web.py` 是本归档采用的当前标定参考主文件。
它定义四点标定、坐标系和保存流程；具体点击坐标会在运行时另存为 JSON。

`vehicle_capture_range_config.example.NOT_CALIBRATED.json` 只是格式示例，明确包含
`"calibrated": false`。本机没有实际标定 JSON，不能使用该示例控制车辆。

实车保存参数的已知位置是：

```text
/home/sunrise/gs132_web/vehicle_capture_range_config.json
```

将实际文件复制到本目录后，应先运行配置校验或人工确认：

- `coordinate_space` 为 `normalized_single_left_search_640x544`；
- `frame_width=640`、`frame_height=544`；
- `calibrated=true`；
- 四点顺序为左上、右上、右下、左下；
- 四边形凸、无交叉，且点均在归一化 `[0,1]` 范围内。
