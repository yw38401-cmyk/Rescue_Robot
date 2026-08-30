# 正式V1电脑遥控前端

本目录只保留Windows UI。RDK侧统一使用`../rdk_control/`；任何脚本都不得直接打开`/dev/ttyS1`。

```text
Windows UI → TCP 8765 → RDK remote模式
           → Unix socket → robot_gateway.py（UART4唯一所有者）
           → V1语义速度命令 → STM32本地参数/闭环/安全保护
```

当前键位：

- `W`前进，0～3000 mm/s；300以上逐步进入STM32的PWM1049高速区；
- `S`倒车，使用独立滑条，默认Mode128实测普通速度300 mm/s、最高800 mm/s；300以上尚待架空逐级验收；
- `A/D`单按及`W+A/D`前进转向自动把线速度限制到已实测300 mm/s，避免直行高速滑条通过`R=v/omega`放大半径；角速度5～60°/s可调，60°/s复用紧凑6/66锚点。`S+A/D`仍使用独立倒车滑条；
- UI每20 ms发送保持命令，并用50 ms释放消抖过滤Windows长按伪松键；确认真实松开、窗口失焦或TCP断开后立即发送零速；
- 红色按钮发送V1紧急停止并锁止STM32；
- 禁止原地转和普通遥控高速撞击档。

启动RDK的`remote`模式后，网关直接在周期心跳中标明remote模式，STM32自动进入`state=5`，不存在第二层“遥控许可”，也不读取PB3/PB4/PB5；三个按钮只用于比赛自主启动。UI口令只防止无关电脑发送命令，UI仍只有收到`state=5`才发送非零命令。遥控运动帧超过500 ms或心跳超过400 ms未更新时立即回零停车，不形成必须复位的`0x0002/0x0003`；连接恢复后重新获得`state=5`即可继续。电池保护按100 kΩ/10 kΩ名义分压工作，UI电压只作近似诊断；原始ADC低于1218连续500 ms或高于1800会锁止运动。

运行：

```powershell
cd "G:\rescue robot"
powershell -ExecutionPolicy Bypass -File `
  ".\pc_remote_control\start_ui.ps1" `
  -RobotHost 10.62.87.204 -Port 8765
```

完整部署、烧录、ADC标定和架空测试步骤见`../docs/formal_firmware_operation_manual.md`。

两路舵机已开放脱杆标定：PC0/JP307方框、PC1/JP308云台。必须先松开W/A/S/D、脱开连杆、使用限流BEC并勾选UI确认框；当前滑块只允许105～162°，断连或模式退出会关闭脉冲。

旧Mode72直连桥、历史HEX和旧速查已归档到：

```text
saved_versions/archives/legacy_pc_remote_mode72_20260826.zip
SHA256 EFAA93B69769FC36D398E89225CC0E45284C69BF511F2F3F39BC6595CEFB75F7
```
