# 四轮低速 + 板载 IMU 振动测试（10 秒）

这是独立有人值守测试工程，不是比赛固件，也不修改正式 `stm32_firmware/`。

## 安全逻辑

- 上电四路 PWM 和方向均为 0；板载 LSM6DS3TR-C 完成 200 点静止校准前不能启动。
- 四轮必须架空。IMU 校准完成且遥测显示 `state=1,imu=2` 后，按 PB3 启动。
- PWM 为 `160/1049`（约 15.3%），四轮向前运行最多 10 秒。
- 运行中 PB3、PB4、PB5 任一按下，任一编码器 600 ms 无有效运动，或 IMU 离开 READY，立即停车且锁存状态，需复位后重试。
- 状态：0 等 IMU，1 等 PB3，2 运行，3 完成，4 按钮中止，5～8 对应 M1～M4 堵转，9 IMU 故障，10 初始化故障。

## 完整操作指令

Windows PowerShell（仓库根目录）：

```powershell
& ".\tests\motor_imu_vibration_10s\tests\run_host_test.ps1"

& "D:\Keil5\UV4\UV4.exe" -r `
  ".\tests\motor_imu_vibration_10s\stm32_firmware\MDK-ARM\motor_imu_vibration_10s.uvprojx" `
  -j0 -o ".\tests\motor_imu_vibration_10s\stm32_firmware\MDK-ARM\build.log"

scp -O `
  ".\tests\motor_imu_vibration_10s\stm32_firmware\MDK-ARM\stm32_firmware\motor_imu_vibration_10s.hex" `
  ".\tests\motor_imu_vibration_10s\rdk\vibration_uart_monitor.py" `
  sunrise@10.60.190.204:/home/sunrise/
```

RDK SSH 终端，先断开 12 V 电机动力再烧录：

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/motor_imu_vibration_10s.hex verify reset exit"

sudo python3 /home/sunrise/vibration_uart_monitor.py \
  --port /dev/ttyS1 \
  --baud 115200 \
  --seconds 25 \
  --output /home/sunrise/motor_imu_vibration.log
```

监视程序启动后保持车静止约 2～3 秒做 IMU 校准；看到 `state=1,imu=2` 后，确认四轮架空，接通 12 V，按 PB3 一次。结束应为 `state=3,elapsed=10000`。

取回日志：

```powershell
scp -O sunrise@10.60.190.204:/home/sunrise/motor_imu_vibration.log `
  ".\tests\motor_imu_vibration_10s\motor_imu_vibration.log"
```

异常时立即按 PB4/PB5；若软件未停车，直接断开 12 V 电机动力。串口脚本只读取数据，不能替代物理断电。

## 构建基线

- Keil ARM Compiler 5.06 update 5：0 Error、0 Warning。
- 故障诊断版增加HAL I2C错误码、SCL/SDA电平和仅在停车故障态执行的9脉冲总线恢复。
- Size：Code 17976、RO-data 1288、RW-data 188、ZI-data 3332。
- HEX SHA-256：`A48B106EE73C38E6A4E1145D7AF744D08BB0FE244F64877924D77F6190FDE3DE`。
