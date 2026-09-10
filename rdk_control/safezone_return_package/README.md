# 安全区返回程序（调试候选）

默认小车已套中物资：搜索、对准安全区左侧物资区中心，停车双目测深、逼近，最后抬框推进。相机管理参考v3，程序包内保存独立副本，不调用v4。控制通过已有robot_gateway执行。

## 重要未解决问题

1. **程序一开始就寻找安全区中四个关键点对应的物资区，而不是先寻找安全区本身。** 当前要求物资区点0/4/5/3全部可信，远处看不清这些点时，即便安全区整体可见也可能无法建立控制目标。应改为：先识别安全区整体，让小车受控逼近，再寻找对应物资区并精确对准。**这个两阶段逻辑尚未实现。**
2. **当前没有区分红蓝安全区。** 没有根据己方阵营选择安全区，不能保证返回正确阵营；多个有效安全区时当前拒绝选择。
3. 现场曾在搜索阶段收到`STM32 fault 0x0023`并退出，原因未定位。停距和推进距离仍需实测，完整流程未通过实车验收。

本包是当前源码快照，打包没有修复上述问题。源码中的`payload_released`表示程序流程完成，不是物资已成功入区的传感器证明。

## 放置与准备

将整个文件夹放到RDK的`/home/sunrise/safezone_return_package`。使用板端已有ROS/StereoNet、网关和`/home/sunrise/gs132_web`辅助文件即可。模型不重复打包，首次运行建立目录链接：

```bash
cd /home/sunrise/safezone_return_package
ln -s /home/sunrise/safezone_pose_runtime/models vision/safezone_pose_runtime/models
```

若链接已存在不必重复执行。程序包里的控制源码独立保存，不覆盖已安装的`rdk_control`；网关仍独占USB CDC。

## 启动视觉（终端一）

```bash
sudo robot-mode stop
cd /home/sunrise/safezone_return_package
sudo env RDK_IP=192.168.1.204 SAFE_ZONE_STANDOFF_CM=30.0 \
  bash vision/safezone_return_runtime_v1/start_safezone_return_vision.sh
```

保持终端运行。应出现`Camera supervisor: bundled v3`并进入`PHASE: SEARCH`。网页：http://192.168.1.204:8090 。IP变化时替换地址。

## 停车调试（终端二，不驱动车辆）

```bash
cd /home/sunrise/safezone_return_package
python3 run_control.py --diagnose --diagnose-seconds 10
curl -s http://127.0.0.1:8090/alignment.json | python3 -m json.tool
```

把安全区放在画面左、中、右位置，观察网页物资区中心和`left/aligned/right`状态；检查观测序号持续增长、时间新鲜。远处看见安全区但没有控制目标，可能就是上述四点门槛问题。不要手工创建停车确认文件来强行切换测深。

## 启动小车（终端二）

先确认物资已套住、场地净空、网关正常。下面读取现场确定的参数，**300 mm停距仅与上述视觉30 cm对应，并非已完成标定**。如果采用其他停距，先把视觉的厘米值同步修改并重启视觉。

```bash
cd /home/sunrise/safezone_return_package
read -r -p "输入已确认的停距（毫米，须与视觉一致）: " STANDOFF_MM
read -r -p "输入已确认的抬框后推进距离（21～200毫米）: " PUSH_MM
sudo python3 run_control.py --permit-motion \
  --standoff-mm "$STANDOFF_MM" --push-distance-mm "$PUSH_MM"
```

这个命令会实际运动。停距允许100～800 mm；非法或缺失参数会拒绝启动。观察搜索、对准、停车测深、接近和抬框推进日志，不要在故障未排查时连续重试。

## 停止与故障检查

小车在终端二按Ctrl+C，再执行`sudo robot-mode stop`；视觉继续运行。关闭视觉在终端一按Ctrl+C。前台控制不要只依赖robot-mode停止其进程。软件停车无效立即切断总电源及舵机BEC。

```bash
sudo robot-mode stop
tail -n 100 /home/sunrise/robot_gateway.log
sudo journalctl -u robot-gateway.service -n 80 --no-pager
ps -eo pid,ppid,args | grep -E '[n]ginx|[m]ipi_cam|[s]afezone_return'
sudo fuser -v /tmp/rescue-switching-vision.lock
```

v3可能遗留nginx，出现占用时先核对进程，不删除锁、不全局杀nginx。`0x0023`需结合当前固件故障码及遥测排查，当前不作未经验证的解释。

## 主机检查

```bash
python3 -B -m unittest discover -s control/tests -v
bash -n vision/safezone_return_runtime_v1/start_safezone_return_vision.sh
bash -n vision/safezone_return_runtime_v1/start_switching_depth.sh
```

主机测试不能代替RDK相机、深度、舵机和完整实车流程测试。
