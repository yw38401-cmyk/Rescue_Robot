# 板载 LSM6DS3TR-C 独立诊断测试

本测试验证新版控制板板载六轴 IMU，不使用外接 JY901P。测试代码接入正式
`stm32_firmware/`，但 `RobotApp_Task()` 仍在每轮主循环强制清零 M1～M4 PWM
和八个方向输出，因此本版本不是运动固件，也不得用于 PID 或落地运行。

## 硬件与配置基线

| 项目 | 配置 |
| --- | --- |
| IMU | LSM6DS3TR-C，三轴加速度计和三轴陀螺仪 |
| I2C | I2C1，PB6=SCL，PB7=SDA，100 kHz |
| 片选 | PB2=`IMU_CS`，I2C模式必须为高电平 |
| 7位地址 | `0x6A` |
| 身份寄存器 | `WHO_AM_I(0x0F)`，板载实测及型号资料对应`0x6A` |
| 测试输出率 | 加速度计和陀螺仪均为104 Hz |
| 测试量程 | 加速度计正负2 g，陀螺仪正负245 dps |
| 遥测 | UART4，PC10/PC11，115200 8N1 |
| 系统时钟 | 8 MHz HSE经PLL到168 MHz；首次须断开电机动力验证 |

104 Hz和两个量程只是原始数据首测配置，不是三环PID最终参数。板载器件没有
磁力计，陀螺积分航向会漂移，不能把本测试当作长期绝对航向方案。

## 实测安装方向

三姿态静止测试确认了板载IMU与车体的安装映射：

| 车体正方向 | IMU方向 | 程序映射 |
| --- | --- | --- |
| 车头/前 | IMU `+Y` | `body_forward = imu_y` |
| 车辆左侧（从车尾看向车头的左侧） | IMU `+X` | `body_left = imu_x` |
| 车辆上方 | IMU `-Z` | `body_up = -imu_z` |
| 从车顶看逆时针航向 | 绕IMU `-Z`旋转 | `body_yaw_rate = -imu_gyro_z` |

当前控制板已完成六面静止标定。固件保留`amg/amag`原始换算，同时增加
`acmg/acmag`校准结果；当前端点只适用于本控制板，更换控制板或IMU后必须
重新标定。Z轴原始零偏约`+283.5 mg`，属于需要继续验证重启重复性和温漂的
较大偏置，不能因为软件校准后合模正常就忽略硬件风险。

## 状态和安全行为

| 状态值 | 名称 | 含义 |
| ---: | --- | --- |
| 0 | `UNINITIALIZED` | 尚未调用初始化 |
| 1 | `WAITING_BOOT` | 等待传感器上电稳定 |
| 2 | `READY` | 身份、配置回读和六轴读取正常 |
| 3 | `I2C_ERROR` | I2C访问失败 |
| 4 | `WHO_AM_I_ERROR` | 能读寄存器但身份不是`0x6A` |
| 5 | `CONFIG_ERROR` | 句柄或配置写入/回读失败 |
| 6 | `CALIBRATING` | 连续采集200个静止样本计算三轴陀螺零偏 |

模块上电等待50 ms后开始识别，配置成功后进入约2秒静止校准。校准期间任一
陀螺原始值绝对值超过2000会清零校准进度并重新累计；这只能排除明显转动，
不能识别匀速缓慢转动，因此上电后必须保持车辆静止直到出现`IMU,READY`。
故障时每500 ms输出一次状态，每1000 ms尝试恢复。I2C访问只在主循环执行且
单次超时10 ms；UART4使用中断发送，回调不延时、不访问I2C、不格式化日志。
任何IMU状态下底盘都持续停车。

## UART4输出

校准时约每100 ms输出一行，`cal`应逐渐增加到`200/200`：

```text
IMU,CAL,who=0x6A,cal=.../200,graw=.../.../...,araw=.../.../...,amg=.../.../...,amag=...,acmg=.../.../...,acmag=...,cfg=40/40/44,cal_reset=...,i2c_err=...,uart_drop=...
```

完成校准后约每100 ms输出一行：

```text
IMU,READY,who=0x6A,graw=.../.../...,araw=.../.../...,gmdps=.../.../...,amg=.../.../...,amag=...,acmg=.../.../...,acmag=...,biasraw=.../.../...,yawrate=...,yaw_mdeg=...,cfg=40/40/44,samples=...,gap=...,i2c_err=...,uart_drop=...
```

故障示例：

```text
IMU,FAULT,state=4,who=0x69,i2c_err=0,uart_err=0,uart_drop=0
```

`graw/araw`是原始16位整数；`gmdps`单位为毫度每秒；`amg/amag`是按数据手册
灵敏度直接换算的原始毫g，`acmg/acmag`是本控制板六面标定后的毫g；
`biasraw`是本次上电静止校准得到的三轴零偏；`yawrate`和`yaw_mdeg`采用从车顶
看逆时针为正。积分按每个有效样本的实际毫秒间隔进行；间隔超过50 ms时跳过
该段并增加`gap`，避免调试暂停或调度堵塞产生角度突跳。`cfg=40/40/44`
分别是`CTRL1_XL/CTRL2_G/CTRL3_C`回读值。

## 电脑端测试

从仓库根目录运行：

```powershell
powershell -ExecutionPolicy Bypass -File stm32_firmware/tests/run_host_tests.ps1
```

## RDK监视

上传脚本：

```powershell
scp -O ".\tests\onboard_imu_lsm6ds3trc\rdk\onboard_imu_monitor.py" sunrise@10.60.190.204:/home/sunrise/
```

在RDK上运行：

```bash
python3 -m pip install --user pyserial
python3 /home/sunrise/onboard_imu_monitor.py --port /dev/ttyS1 --output /home/sunrise/imu_raw.csv
```

## 首次实车步骤

1. 物理断开12 V电机动力和舵机BEC，只给STM32逻辑供电。
2. 烧录前确认PB2默认高、PB6/PB7为I2C1、四路PWM初值为0。
3. 烧录并复位后完全不触碰车辆，确认先出现`IMU,CAL`且`cal`增加，随后出现
   `IMU,READY`、`who=0x6A`、`cfg=40/40/44`和`yaw_mdeg=0`附近。
4. READY后继续静置至少10秒，确认`yaw_mdeg`不会快速单向漂移，某一加速度轴
   绝对值接近1000 mg；具体安装轴向仍为`TODO`。
5. 从车顶看逆时针缓慢转动一整圈并回到原车头方向，确认`yaw_mdeg`接近
`+360000`；顺时针一圈应接近`-360000`。
6. 轻微敲击或晃动控制板，确认数据连续、没有I2C错误或异常复位。
7. 先停止监视并断电，再检查日志；本轮禁止接通电机动力。

出现控制板反复复位、I2C错误持续增加、器件发热、异味或供电异常时，立即
切断逻辑电源和整车总电源。不得通过短接I2C、热插拔或带电测阻来排查。

控制板说明书的器件型号、I2C地址和接线均按板载LSM6DS3TR-C执行；说明书中
`WHO_AM_I=0x69`与板上连续实测`0x6A`不一致。由于实测时I2C错误为0，且
LSM6DS3TR-C的身份值为`0x6A`，测试程序按`0x6A`判定，避免把正常器件误报故障。
