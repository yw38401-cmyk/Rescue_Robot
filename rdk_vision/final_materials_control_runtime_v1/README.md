# 新四物资模型主控视觉入口

本目录提供一套独立的新视觉入口，不覆盖旧程序。它把新四物资YOLO模型
接入现有SEARCH、中心走廊、目标锁定、停车确认和StereoNet短突发测距
流程，同时保持`alignment.json`与`materials_approach.py`的接口不变。

类别顺序：

```text
0 ordinary_green_cube
1 core_black_triangular_pyramid
2 hazard_lightblue_cube
3 casualty_orange_cuboid
```

物资类别完全来自YOLO。OpenCV仍用于图像转换、letterbox、中心走廊几何、
画框和网页JPEG，但不再使用HSV或像素颜色对YOLO结果过滤、纠正或改类。

## 运行方式

推荐安装为独立systemd服务，使视觉只启动一次并保持常驻：

```bash
sudo robot-mode stop
sudo systemctl disable --now rescue-triggered-depth-verify.service
cd /home/sunrise/final_materials_control_runtime_v1
chmod +x start_final_materials_control_vision.sh
sudo install -m 0644 rescue-final-materials-vision.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now rescue-final-materials-vision.service
```

检查视觉状态：

```bash
systemctl status rescue-final-materials-vision.service --no-pager
curl -fsS http://127.0.0.1:8086/alignment.json
```

旧视觉服务和新视觉服务会争用同一个MIPI相机及8086端口，不能同时运行。
现有`open camera`快捷命令仍指向旧服务；使用本版本时应通过上面的
`rescue-final-materials-vision.service`启动和查看视觉，不要再执行
`open camera`。这只影响视觉服务入口，不改变`robot-mode`车辆控制命令。

默认识别阈值为`0.60`，SEARCH处理不人为限速（`SEARCH_MAX_FPS=0`），网页为5 FPS。网页帧率较低
不代表YOLO推理帧率较低；实际推理帧率查看`/alignment.json`中的`fps`。

随后每轮只启动材料控制：

```bash
sudo robot-mode materials-approach
```

每轮只停止车辆控制，视觉继续运行：

```bash
sudo robot-mode stop
```

不要使用`stop all`，除非确实需要同时关闭视觉。任何失控、异响、堵转或
碰撞风险应立即执行`sudo robot-mode stop`；软件停止无效时切断整车总电源。

## 调试字段

网页主状态在目标框进入中心区域至少90%、连续两帧确认后显示“已对准”；
检测框移出区域或目标丢失后显示“SEARCH”。内部`operation_mode=search`
仍用于控制接口，不等同于网页状态。`display_state`只用于显示，不改变
停车测深握手和DISTANCE_CMD。测深暂停推理时显示“测深中”，恢复后重新判断。

`http://<RDK-IP>:8086/alignment.json`保留原控制字段，并新增：

- `classification_source: "yolo"`
- `model_schema: "final_materials_v1"`
- `score_threshold`
- `detections`：SEARCH当前四类检测、置信度、框和是否位于中心走廊

`safe-zone.json`会明确返回`available=false`。本模型没有安全区类别，安全区
必须由独立模型识别。

最终逼近继续使用现有STM32 `DISTANCE_CMD`，本版本不在定距离动作执行期间
发送视觉角速度修正。

## SEARCH性能优化与实测（2026-09-09）

新入口在SEARCH中取消旧HSV获取目标阶段强制逐帧BGR的开销，只按网页频率
生成彩色图、画框和提交JPEG；纯NV12模型输入仍逐帧处理。相同尺寸且无旋转
的NV12缩放直接返回连续数组，其他缩放、旋转、letterbox和框映射不变。
沿用原有“只处理最新一帧”队列，不积压旧图像。未更改检测阈值、90%覆盖率、
两帧确认、危险拒绝、DEPTH身份绑定或DISTANCE_CMD。2026-09-09实车快速转向
出现相邻帧检测框IoU不足并反复停车，因此目标锁定在原“同类别且IoU达标”
之外增加有界中心位移回退：中心移动不得超过目标框对角线的0.75倍，框面积
相似度不得低于0.35；越界仍按丢失处理。目标前缀过滤由独立可测试函数执行，
`ordinary_`模式不会获取橙、黑或蓝目标。

注意：本仓库主控入口仍复用旧supervisor，其相机配置是双目30 FPS采集，
SEARCH只取左目且StereoNet不收帧。这不等于硬件只开启单目。板端若使用
不同的单目SEARCH启动器，必须先比对其实际文件；本次没有修改相机生命周期，
也没有未经驱动验证就强行设置60 FPS。DEPTH处理参数不变。

停车、保持视觉运行，在RDK上进行至少60秒测速：

```bash
sudo robot-mode stop
python3 /home/sunrise/final_materials_control_runtime_v1/measure_search_fps.py --seconds 60
```

分别测空场搜索、多目标、移动目标和开网页场景。`processed_fps`使用完成帧数
差值而非瞬时显示FPS；`received_fps`是应用回调吞吐，不是传感器硬件帧率。
同时查看preprocess/inference/postprocess/JPEG耗时。测深暂停或进程重启区间跳过。
使用同一场景与旧版对比；先预热，持续运行观察温度和掉帧，不能把短时峰值当成
稳定上限。输入停止时应看到实测吞吐降至0，不能继续信任旧状态上的fps字段。

要测无预览的SEARCH性能，将启动环境设为`SEARCH_WEB_FPS=-1`（网页图像不再更新，
JSON状态仍更新）；恢复默认5即可回退预览。`SEARCH_MAX_FPS=30`可恢复原处理上限。
部署时须同时复制新增的`search_performance.py`。本地单元测试不代表板端达到20/30 FPS。
实车复验前先静止移动物块验证对准/出线/危险拒绝，再验证停车测深及原距离动作。
异常立即`sudo robot-mode stop`；停止无效切断整车总电源。
