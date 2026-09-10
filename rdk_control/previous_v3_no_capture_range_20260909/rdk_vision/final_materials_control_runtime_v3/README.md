# SEARCH优化候选 v3

独立版本，v1/v2保持不变。依赖同级v1、v2目录、四类别模型及原
`/home/sunrise/gs132_web`基础模块和标定。未部署、未实测达到20 FPS。

## 修改

- SEARCH对objectness原始logit做保守预筛，再用原sigmoid和原置信度阈值
  完整判定，减少背景候选的指数计算。NMS预计算框面积，排序、IoU阈值和保留数不变。
- SEARCH的OpenCV线程默认1，减少小图像操作的线程调度；可用
  `SEARCH_CV_THREADS=0`对照。性能收益必须板端实测，不改模型/分辨率/0.60阈值。
- JSON新增`yolo_decode_ms/nms_ms/target_select_ms/alignment_ms`，以及总回调数
  `input_messages`和相邻重复时间戳计数`duplicate_stamps`。重复计数仅用于诊断，
  不是硬件帧率，也不改变原队列或帧有效性判定。`performance_version=search_v3`
  用于确认确实在运行新版。测速脚本输出这些字段；耗时是轮询采样，不是全帧均值。
- 锁由独立Python监督进程持有，标记不可继承并以`close_fds=True`启动视觉。
  Bash/ROS/nginx不再收到锁FD，监督进程等待视觉退出后关闭锁，不删除锁文件。
  启动必须通过本目录启动入口，不能直接执行`start_switching_depth.sh`。
- 仍是SEARCH左目采集，停车后双目测深，再恢复左目；身份锁、90%覆盖率、
  两帧确认、主控15秒超时、DISTANCE_CMD和所有底盘保护不变。DEPTH不安装新数学优化。

## 首次停车测试

上传整个v3目录，保持已有v1/v2和模型目录。先停止车辆和旧视觉。
如旧v2留下nginx锁，先运行v2的`release_vision_lock.py --release`一次；
v3不会强抢旧锁，也不自动关闭不明nginx。

```bash
sudo robot-mode stop
cd /home/sunrise/final_materials_control_runtime_v3
python3 test_lock_isolation.py
sudo env SEARCH_MAX_FPS=0 SEARCH_WEB_FPS=-1 bash start_final_materials_control_vision.sh
```

第二个终端，视觉预热后运行：

```bash
python3 /home/sunrise/final_materials_control_runtime_v3/measure_search_fps.py --seconds 60
```

与v2的16.97 FPS基线使用相同物块、摆位、光照和温度对比，记录所有细分耗时。
关闭预览时网页无图是正常的；需要看图用`SEARCH_WEB_FPS=5`重新启动。
仅在停车且旧实例退出后重启，不要同时开两个实例。

`test_lock_isolation.py`只创建临时测试锁和受控Python子进程，不接触车辆或
正式视觉锁；验证“子进程仍活着，所有者关闭FD后锁可立即重新获取”。Windows
不支持flock，跳过该真实Linux测试；不能把mock测试当成板端验证。

测试结束Ctrl+C，执行`sudo fuser -v /tmp/rescue-switching-vision.lock`应无持锁者，
再启动v3复验不再出现残留锁。若仍有持锁者，保留PID/命令输出，不删除锁。
静态帧率和锁测试通过后，再架空验证真实停车握手、切换超时及身份绑定，最后才
允许有人值守的单轮实车距离动作。未验证Linux相机切换/散热/模型精度，不能用于无人比赛。

异常先`sudo robot-mode stop`；前台视觉Ctrl+C，服务使用
`sudo systemctl stop rescue-final-materials-fast-vision.service`。
软件停止无效立即断电。v3不发送电机命令，也未修改STM32引脚、DMA、中断或网关。
