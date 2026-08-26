# 四轮速度P环 + 板载IMU高频窗口测试

> 2026-08-26收口说明：本目录中的Mode78～128属于65 mm轮调参历史，
> 不再作为正式固件入口。最终参数已经迁入`../../stm32_firmware/`，现场只保留
> `hardware_rollback/`中的三份最后通过HEX和`docs/`实车证据。旧宏测试源码、
> Keil工程和专用主机测试已压缩到
> `../../saved_versions/archives/legacy_motor_pid_modes_20260826.zip`后从当前树删除；
> 禁止恢复后继续在原4600余行的`motor_four_speed_pid.c`上叠加新Mode。

# 2026-08-26 Mode119右90°停800 ms左90°镜像测试

Mode119把已通过的Mode118顺序镜像为`phase=3`右90°、`phase=2`四PWM/方向脚全低800 ms、`phase=1`左90°，两段仍分别复用Mode117/116的四轮前进FF0.70参数。完整主机回归通过；Keil ARMCC5全量重建0 Error/0 Warning，Code 28548/RO 1780/RW 500/ZI 4412，66引用缺失0。HEX 85461 bytes，SHA-256`C4066BAA0236AEF1AA74880AD163E6CC173FDEB57C0F8ED2D84DED45BDB04B4F`。尚未烧录或实车验证，计划见`docs/wheel65_mode119_right90_left90_mirror_test_plan.md`。

# 2026-08-26 Mode118左90°停800 ms右90°往返测试

Mode118按`phase=1/2/3`执行Mode116左90°、PWM/方向脚全低800 ms、Mode117右90°，两段均保持四轮前进和FF0.70，总硬超时8秒。最终检查净朝向和相对原中心线的横向漂移；因为两个动作都是向前圆弧，最终会沿原始方向前移，并非回到起点。完整主机回归通过；Keil 0 Error/0 Warning，Code 28608/RO 1780/RW 500/ZI 4412。HEX 85633 bytes，SHA-256`A4F740E0FC344DB0A206F7433E2800EB04C9DCD8B5DCECB5370B56407AB2600A`。计划见`docs/wheel65_mode118_left90_right90_round_trip_test_plan.md`。

# 2026-08-26 Mode117 FF0.70右转90°验证

Mode117镜像已落地通过的Mode116：四轮全部前进，左外轮快、右内轮慢，目标−90°并在−89°越线硬停；FF0.70、60°/s、PWM1049和安全保护不变。显式遥测`ykp=40,yki=20,yff=700`。完整主机回归通过；Keil 0 Error/0 Warning，Code 28600/RO 1780/RW 500/ZI 4412。HEX 85617 bytes，SHA-256`A997DE84D0A55B46E22335DDD9567F64D20E9865BDB3F51E491416E645C1B401`。计划见`docs/wheel65_mode117_right90_ff070_test_plan.md`。

# 2026-08-26 Mode116 FF0.70左转90°验证

Mode116不覆盖已三轮落地通过的Mode112，完整保留四轮同向左转、内轮最低6、外轮最低20、目标60°/s、89°越线硬停、PWM1049和5秒硬超时，只把Mode115选出的角速度前馈0.70带回90°动作验证。完整主机回归通过；Keil 0 Error/0 Warning，Code 28608/RO 1780/RW 500/ZI 4412。HEX 85633 bytes，SHA-256`BE9E8D1B0A21025D42154BBB57ADCAA9459882B90E28D4CA4F2BAB523648AE8C`。计划见`docs/wheel65_mode116_left90_ff070_test_plan.md`。

# 2026-08-26 Mode115角速度前馈0.60/0.65/0.70自动扫描

Mode115针对Mode114目标60°/s、长时稳态约80°/s的问题，保持四轮同向左转、内轮最低6、外轮最低20、PWM1049及全部安全保护，连续运行45秒并按`phase=1150/1151/1152`依次扫描前馈0.60/0.65/0.70，每档15秒。统一网关脚本先验证`mode=115,state=0/1,PWM0`再发送专用语义授权；授权超过200 ms未刷新，STM32立即`state=4`停车。首轮实车暴露等待态授权未传入控制模块的问题，现已用“未武装只读匹配新鲜80/0帧”修复并增加回归测试。完整主机回归和RDK 27项测试通过；Keil全量重建0 Error/0 Warning，Code 26840/RO 1776/RW 508/ZI 4412。修正版HEX 80646 bytes，SHA-256`519E9362B88DBB4A26706AADE33F88503F62D7792C8C514B1E5380695483944E`；旧哈希`9B628F...`禁止使用。计划见`docs/wheel65_mode115_yaw_feedforward_sweep_test_plan.md`。

## 2026-08-26 Mode114复用Mode112左转参数的180秒IMU测试

Mode114不再强制直径1 m，完整复用Mode112已三轮落地通过的运行段：四轮同向前进，左侧内轮6、右侧外轮80 counts/20 ms，60°/s，PWM1049。只取消90°越线停车和角度末端降速，累计yaw只记录；有效运动180000 ms后正常停车，理论累计10800°（30圈）。完整主机回归通过；Keil 0 Error/0 Warning，Code 26592/RO 1768/RW 500/ZI 4412，66引用缺失0，HEX 79926 bytes，SHA-256`A56DBA711012B180A6363B593468482C4FD1D655B88AFC9D2D47FE71FBA76422`。工程`stm32_firmware/MDK-ARM/motor_imu_circle_mode112_180s_65mm_remote.uvprojx`，HEX`stm32_firmware/MDK-ARM/stm32_firmware/motor_imu_circle_mode112_180s_65mm_remote.hex`。实车前10 s必须专注观察四轮持续滚动和轨迹，异常立即PB5。

## 2026-08-26 Mode113板载IMU直径1 m圆周180秒测试（实车失败）

Mode113落地仅运行8.4 s即进入`state=5`堵转并安全清零四PWM。日志显示M1在7.8 s左右已停转，M2/M4长时间PWM240饱和，最终`d1/d2/d3/d4=-3311/+6362/-5242/+6603`、`arel=56.119°`。因此不得继续用Mode113做三分钟测试，改用复用Mode112实车已通过左转参数的Mode114。失败日志为`docs/wheel65_mode113_imu_circle_d1m_180s_ground_1.log`。

## 2026-08-26 Mode112四轮同向高速左转90°、89°越线即停

Mode111实车证明反向内轮会使M3堵转并形成意外轮胎支点，因此Mode112恢复四轮全部向前滚动：左侧内轮最低6、右侧外轮最低20 counts/20 ms，内外比例0.075，最大目标80、60°/s、PWM1049；目标90°，`arel>=89°`在写入新PWM前立即统一停车，不进入末端慢爬。保留方向保护、四轮堵转、PB5、低压、双看门狗、IMU故障和5秒硬超时。工程`stm32_firmware/MDK-ARM/motor_fast_rolling_left90_crossing_stop_65mm_remote.uvprojx`，HEX`stm32_firmware/MDK-ARM/stm32_firmware/motor_fast_rolling_left90_crossing_stop_65mm_remote.hex`；完整主机回归通过，Keil 0 Error/0 Warning，Code 28576/RO 1772/RW 500/ZI 4412，66引用缺失0，HEX 85527 bytes，SHA-256`6795CB6307A926632FFD4CCD79DCCCED98E8FCB61DC65282DD6D822094E49288`。用户完成三轮落地并确认基本稳定；首轮独立日志为1.509 s、`state=3,arel=+89.303°`、四PWM0、诊断全0，后两轮为现场观察通过。现冻结为左转90°实车基线，分析见`docs/wheel65_mode112_fast_rolling_left90_ground_1_analysis.md`。

## 2026-08-26 Mode111恢复高速、更小半径左转90°、越线即停

按用户要求撤销Mode110的转向降速，恢复60°/s、PWM1049、轮速目标80 counts/20 ms、yaw差速上限80和修正上限220；左侧内轮反转为右侧外轮的0.40倍。首轮在600 ms、`arel=+40.936°`进入`state=7`，M3累计仅19 counts而M1/M2/M4为481/826/1085，确认M3堵转并形成意外轮胎支点；最终四PWM0且其他诊断为0。Mode111停止使用，分析见`docs/wheel65_mode111_compact_fast_left90_ground_1_analysis.md`。

## 2026-08-26 Mode110低速更小半径左转90°、越线即停

Mode109因高速跨过狭窄完成带后继续旋转而永久禁用。Mode110首先修复为单向越线即停：每周期写PWM前检查`arel>=89°`，直接跳过完成带也立即清零`tl/tr/yrt/ydiff/yint`、四PWM和八方向脚。机械参数改为45°/s、PWM640、外轮目标上限60、左内轮反转为外轮0.40倍，以降低速度并缩小半径；5秒硬超时。专项测试模拟越过目标5°仍立即停车，完整回归通过。工程`stm32_firmware/MDK-ARM/motor_compact_left90_crossing_stop_65mm_remote.uvprojx`，HEX`stm32_firmware/MDK-ARM/stm32_firmware/motor_compact_left90_crossing_stop_65mm_remote.hex`；Keil 0 Error/0 Warning，Code 28552/RO 1768/RW 500/ZI 4412，66引用缺失0，SHA-256`D70AF068619CEA37D33B71B108D3D332CC0E0B244954FF2806CFA179FCD867B8`。用户随后要求恢复转向速度，该版未进行正式验收并停止使用，由Mode111接替。

## 2026-08-26 Mode109恢复高速小半径左转、89.5°直接停车

Mode109实车高速跨过±0.5°完成带后没有停车，角度误差变号但固定方向脚继续左转，最终5秒硬超时时`arel=+487.765°`。该版危险并永久禁用，分析见`docs/wheel65_mode109_fast_tight_left90_hard_stop_ground_1_analysis.md`。

## 2026-08-26 Mode108连续滚动左转90°、到角直接停车

Mode108落地4秒硬超时只达到`arel=+32.822°`；右侧长期PWM275饱和但仅13～24 counts/20 ms，最终`d1/d2/d3/d4=-2209/+3700/-2805/+3466`，速度、角度和半径均未达到目标。最终四PWM0且全部诊断0。该版停止使用，分析见`docs/wheel65_mode108_continuous_left90_hard_stop_ground_1_analysis.md`。

## 2026-08-26 Mode107落地主动短刹脉冲左转90°（失败，停止使用）

Mode107执行12个脉冲后以`elapsed=2400,state=11,arel=+0.968°`停车，累计`d1/d2/d3/d4=-210/+243/-215/+247` counts。左右轮程过于接近，落地主动短刹未形成支点；频繁停走带来明显缓冲却几乎没有转角。最终四PWM0且全部诊断为0。该版禁止再次落地运行，分析见`docs/wheel65_mode107_brake_pulse_left90_ground_1_analysis.md`。

## 2026-08-26 Mode106架空双左轮同步短刹测试

Mode106在M1、M3单轮候选短刹均已架空通过后，保持相同20 counts/20 ms、两次1000 ms起转、600 ms自由滑行观察、800 ms停顿、120 ms候选短刹和600 ms后观察，同时驱动左后M1与左前M3。候选阶段两轮同时为`IN1=IN2=H、PWM1049`；右侧M2/M4全程方向脚全低、PWM0。M1/M3分别闭环并同时参与堵转判定，PB5、低压、通信/运动看门狗、IMU故障和5 s硬超时保留。工程为`stm32_firmware/MDK-ARM/motor_brake_truth_dual_left_65mm_remote.uvprojx`，HEX为`stm32_firmware/MDK-ARM/stm32_firmware/motor_brake_truth_dual_left_65mm_remote.hex`。完整主机回归通过；Keil 0 Error/0 Warning，Code 25676/RO 1772/RW 492/ZI 4348，66个引用缺失0，SHA-256`54E320CE36F69722CA2A9215327AF3A7CB23A0F36FFC573FF69C695CB16AA80D`。当前只完成软件/构建验证，必须四轮可靠架空且首次只运行一轮，禁止落地。

## 2026-08-26 Mode105架空M3制动真值测试

Mode105保持Mode104的20 counts/20 ms、两次1000 ms起转、600 ms自由滑行观察、800 ms中间停顿、120 ms候选短刹和600 ms后观察不变，只把唯一活动轮改为左前M3。M1/M2/M4全程方向脚全低且PWM0；候选阶段仅M3为`IN1=IN2=H、PWM1049`。保留PB5、低压、通信/运动看门狗、IMU故障、M3起转堵转和5 s硬超时；任意停止路径恢复四方向脚全低、四PWM0。工程为`stm32_firmware/MDK-ARM/motor_brake_truth_m3_65mm_remote.uvprojx`，HEX为`stm32_firmware/MDK-ARM/stm32_firmware/motor_brake_truth_m3_65mm_remote.hex`。完整主机回归通过；Keil 0 Error/0 Warning，Code 25644/RO 1772/RW 492/ZI 4348，66个引用缺失0，SHA-256`11F734F2A0AFC15EA37ADC668098E3B3BE0840ECCE06991D0CE1CB0FC43C3F68`。当前只完成软件/构建验证，必须四轮可靠架空后实测，禁止落地。

## 2026-08-26 Mode104架空M1制动真值测试

Mode103实车证明方向脚全低、PWM0会让内轮被动拖行，不能继续用于小半径转向。Mode104只在四轮可靠架空时比较左后M1自由滑行与候选短刹：两次均以20 counts/20 ms运行1 s；第一次全低/PWM0观察600 ms，第二次按TB6612FNG资料候选`IN1=IN2=H、PWM1049`仅保持120 ms，随后立即恢复全低/PWM0。其余三轮全程PWM0，PB5/低压/链路/IMU/M1堵转/5 s硬超时保留。工程为`stm32_firmware/MDK-ARM/motor_brake_truth_m1_65mm_remote.uvprojx`，HEX为`stm32_firmware/MDK-ARM/stm32_firmware/motor_brake_truth_m1_65mm_remote.hex`。完整主机回归通过；Keil 0 Error/0 Warning，Code 25628/RO 1772/RW 492/ZI 4348，66个引用缺失0，SHA-256`7B9BEA5ACB159AE376825BC524A2CB1B4E1ADB952C405E2FA5C566F0207078E0`。该候选尚未实物确认，禁止落地。

独立有人值守架空测试，不是比赛固件，不修改正式`stm32_firmware/`。

2026-08-24起，新的调车入口统一放在`../../rdk_control/`：底盘使用`robot-mode chassis-test`，舵机使用`robot-mode servo-test`，遥控和自主也复用同一UART网关。本目录中的Mode72～77独立服务/固件继续作为历史验证与现场回退，不再作为新增模式的复制模板。统一网关已于2026-08-25部署并通过零速待机；下文旧服务和独立固件内容按对应测试轮次保留为历史记录。

当前底盘算法状态与下一阶段实现方案统一查看`../../docs/chassis_control_algorithm_baseline.md`。本README以下内容是按测试轮次保留的历史参数和操作记录；独立工程已完成逐轮PWM域`kS+kV`、固定PI、低速混合测速，并生成S形双向30 cm距离闭环`mode=45`。这些算法尚未接管正式PWM路径；受限自适应PI、RDK相对位姿和自动脱困也尚未实现。

## 2026-08-24：向前1.5 m高速S形定距离测试`mode=77`

- 工程：`stm32_firmware/MDK-ARM/motor_forward_distance_1p5m.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_forward_distance_1p5m.hex`。
- 沿用Mode48三轮落地验证过的目标50 counts/20 ms、3000 counts减速区、400 ms S形加速和最低6 counts/20 ms；按当前48 mm轮实测`7.067 counts/mm`将1.5 m目标设为10601 counts。
- 15 s未到点硬超时停车；PB3启动/停车，PB4/PB5停车，保留PWM240限幅、逐轮堵转和IMU故障停车。它不是比赛固件，也不适用于计划中的65 mm新轮。
- 全量主机回归通过；Keil构建0 Error、0 Warning，Code 22548、RO-data 1596、RW-data 356、ZI-data 4276。HEX SHA-256：`966EC1181ED4F93B38941340ECFFC7C74ACBE67E3C87AB520C5480721EBEFF40`。实车1.5 m结果待验证。

## 当前电脑遥控入口：Mode72

当前RDK为`10.62.87.204:8765`，RDK端已迁移为`robot-gateway.service`唯一占用UART4并由`robot-mode@remote.service`持有遥控租约。电脑遥控工具统一位于根目录`pc_remote_control/`；UI启动时使用`windows/robot_remote_ui.py --host 10.62.87.204 --port 8765 --token <口令> --auto-connect`，口令只从启动参数注入，不写入仓库。统一网关复位后零速遥测已确认`state=2,link=1,lfault=0,PWM0`；标准WASD为W前进、S受限倒车、A/D转向，松开即普通停车，原地旋转仍禁止。下方历史轮次保留当时地址；2026-08-25后的新命令统一使用`10.62.87.204`。

零速UI断开时RDK继续发送READY心跳和零速度帧，允许重连且不会误锁；运动中断线、150 ms电脑命令超时、RDK服务死亡、急停、堵转或IMU故障仍由STM32停车锁止。UI遥测为1 Hz精简SPD4，完整日志在`/home/sunrise/pc_remote_bridge.log`。首次非零动作必须在空旷区域低速短按；异常立即松键或按S，必要时按UI急停/PB5并切断电机主电源。

## 第六十一轮：PB4独立倒车左转90°`mode=76`

Mode75首轮完整路线日志显示前进左转`+93.767°`与倒车右转`−93.787°`的IMU角度闭环对称，但第二次右侧轮程少约9%～10%，因此不直接按完整路线终点调参。Mode76只执行一个动作：PB3校准，三响后PB4启动；四轮倒车，左外侧最高50、右内侧6 counts/20 ms，使车体顶视逆时针左转，内部目标+94°、完成容差±0.25°。PB5唯一急停，12 s硬超时、600 ms堵转、双看门狗、IMU故障、10.8 V欠压和PWM300上限均保留。

工程为`stm32_firmware/MDK-ARM/motor_rdk_reverse_left90_mode76.uvprojx`，HEX为`stm32_firmware/MDK-ARM/stm32_firmware/motor_rdk_reverse_left90_mode76.hex`。专项、全部独立历史回归及正式STM32回归通过。早期已烧录件为Code 29364/RO 1780/RW 456/ZI 4424、SHA-256`36B340C53F0C01BDD4FB200E41C5BF50CE010705CAFD70CBAAE0657E1DCF2812`，当时OpenOCD已`Verified OK`；随后Mode72电脑遥控覆盖了该固件并禁用Mode76服务。2026-08-24提交前重建件SHA-256为`2C2D77A6C1510833CA658334E1814623D6DD348ABF7E5D936BE6B72A00E8E509`，但首轮落地已确认该版本存在持续控制方向覆盖缺陷，禁止继续使用。独立日志仍使用`/home/sunrise/mode76_reverse_left90.log`。

首轮落地时，启动瞬间的左50/右6在下一个20 ms周期被通用转向分支覆盖为左6/右最高50，实车倒车约450°后以`state=11`硬超时停车，最终`arel=-448926`。持续闭环现已对Mode76保持左外侧快、右内侧慢，并增加闭环后与负yaw扰动回归；同时增加300 ms后相对yaw越过-5°立即`state=4`锁止停车的方向保护。全量主机回归通过，Keil 0 Error/0 Warning，Code 29452/RO 1780/RW 464/ZI 4424，新HEX SHA-256为`BAC43528278B50C4B10515F4F5373C8921962FDD53CE93A3C662E14F7D61F1DD`。旧`2C2D77A6...E509`和中间件`2C8A289B...00335`均禁止使用。用户决定跳过架空后，新件首个有效落地样本6.000 s正常`state=3`完成，最终`arel=+93.782°`且主观转向效果很好；M3饱和和外侧前后轮程差仍需同固件再重复两轮确认。

## 第六十轮：PB3直线4 m、PB4 2 m L形原路往返常驻测试`mode=75`

Mode75仍是独立测试固件，不修改正式比赛固件。上电后PB3第一次只启动板载IMU校准；IMU和RDK链路都就绪后蜂鸣3次。此后PB3仍选择已验证的4 m直线。PB4改为11阶段闭环路线：前进2 m、停800 ms、左转90°、停、前进2 m、停、倒车2 m、停、倒车右转90°、停、倒车2 m回起点。四段直线均复用STM32四编码器本地距离闭环、S形启停、300 mm/s上限、最低6 counts/20 ms及处理后yaw/编码器航向；倒车段显式翻转逐轮编码器符号、航向差速和前馈方向。两次转向严格互逆，均复用实车成功的左6/右最高50 counts、40°/s、PWM300及内部±94.0°动态目标；该补偿不修改全局IMU比例、PB3直线或NMPC状态。整条路线60 s硬超时，PB3直线仍PWM240；PB3/PB4运行中不停车，PB5是唯一按钮急停。

每个动作段完成都会提示：前5个中间段各短鸣150 ms，最后回起点使用正常完成600 ms长鸣，共6次；普通故障/急停改为“短-长”重复3组，10.8 V/500 ms欠压锁止仍持续鸣响。600 ms逐轮堵转、400/200 ms通信/运动看门狗、IMU故障、PWM限幅和换向前全停均未放宽。

首次实车PB4已经被识别为`act=2,phase=350`，但RDK零速度保活帧误取消了STM32本地首段2 m距离闭环，表现为`dtgt/PWM`立即归零。修复后PB4路线中的零速帧只刷新看门狗，不取消本地距离段；PB3由RDK控制的距离动作仍保留原取消语义。新增测试连续注入零速帧并确认`state=2,phase=350,dtgt=14134`保持。常驻脚本遇到STM32故障锁存时继续安全零速与心跳并等待人工复位，不会自动恢复电机或在本轮期限后退出。

工程为`stm32_firmware/MDK-ARM/motor_rdk_button_straight_turn_mode75.uvprojx`，HEX为`stm32_firmware/MDK-ARM/stm32_firmware/motor_rdk_button_straight_turn_mode75.hex`。PB4完整路线、零速保活、反向符号、五次全停、阶段计数、PB5和短长故障音专项及完整独立历史回归、正式STM32主机回归均通过。早期已烧录路线修复件为Code 29360/RO 1780/RW 456/ZI 4424、SHA-256`103A8F189A5AB2FC80826AFE161DC18F932CD74F4AEAB7BC561163CE7C971808`，当时OpenOCD已`Verified OK`。2026-08-24按当前共享源码重新全量构建仍为0 Error/0 Warning，Code 29388/RO 1780/RW 464/ZI 4424，当前本地HEX SHA-256为`8311AA393C2A2EA4A8AF2AA1D1DE337969C620C62D6B1A349D8C120768FD25E4`，尚未重新烧录。初版路线HEX `4610A039...`已废弃；成功单次90°回退件仍保留为`/home/sunrise/mode75_rollback_1FF582E6.hex`。

## 第五十八轮：RDK常驻、可重复单侧驱动左转30°`mode=74`

Mode74是独立落地转向首版，不修改正式比赛固件。为避免此前反向原地转向的堵转风险，本版不让内侧轮反转：左侧M1/M3方向脚保持低且PWM固定为0，右侧M2/M4仅向前驱动；STM32使用已校准的板载IMU相对yaw和角速度环在约30°处闭环停车。右侧目标上限15 counts/20 ms，目标角30°、允许误差1°、动作硬限时12 s。它追求当前已验证方向下的最小实用半径，但不是几何零半径原地转向，也不是NMPC接管。

RDK以systemd服务常驻，持续发送V1心跳与合法零速度帧，因此每次正常完成后不必重启RDK、重启服务或重新给整车上电。每轮操作固定为：第一次PB3开始IMU校准；IMU就绪且RDK链路就绪后蜂鸣器短响3次；第二次PB3开始左转。正常`state=3`完成后，再按PB3即可进入下一轮校准。常驻服务对`/home/sunrise/mode74_single_side_left30.log`使用追加写入，服务或RDK以后重启也不覆盖旧记录。PB3运行中急停、PB4/PB5、通信看门狗、运动指令看门狗、堵转或IMU故障仍进入锁止，不允许用循环逻辑自动恢复，须复位STM32并排查原因。

本版同时启用常驻3S低压保护：PC3/ADC1_IN13按板载100 kΩ/10 kΩ分压每20 ms采样，连续500 ms低于10.8 V即进入`state=12`，四轮PWM、方向、目标和积分立即清零，蜂鸣器持续鸣响，电压回升也不能自动恢复，必须更换/充电电池并复位STM32。遥测新增`bat/braw/blow/badcf`。10.8 V是偏保守的预标定阈值，ADC 3.3 V基准与分压误差仍须用负载下万用表实测校准；这一路只承担安全保护，不进入NMPC状态或前馈补偿。

工程为`stm32_firmware/MDK-ARM/motor_rdk_repeat_single_left30_mode74.uvprojx`，HEX为`stm32_firmware/MDK-ARM/stm32_firmware/motor_rdk_repeat_single_left30_mode74.hex`。低压锁止、Mode74专项和完整历史主机回归通过；Keil ARMCC5 Rebuild为0 Error/0 Warning，Code 27328、RO-data 1768、RW-data 436、ZI-data 4412；65个工程引用缺失0；HEX SHA-256为`9E505EAA1DA2DABF33DAD6FC7526DCED71A7C6F54C42320A38819EF6EB2D357D`。2026-08-23已通过RDK `192.168.1.204`上传并由OpenOCD完成`Verified OK`，Mode74服务为`enabled/active`；静止遥测名义电压约11.62～11.63 V、`blow=0,badcf=0`。ADC读数尚未用万用表校准，实车转角、半径、重复轮间一致性及人为欠压锁止尚未验证。

## 第五十六轮：V1主动链路零速/低速验收`mode=72`

当前新增`processed_imu_yaw.py`，在RDK侧把独立复核结果追加为`RDKYAW`：`raw/filt/bias/rate/yaw/wm/adapt/reason/conf/pidok/poseok`；`poseok`在无外部位姿时固定为0。固定振动与地面直线日志回放分别把约+3.05°/+4.87°原始漂移降到+1.03°/+1.09°，同时保留中速左右约±29°真实转角。STM32另以同结构的20 ms版本处理本地原始gyro，并只在新的定距离直线执行层做航向保持；`pyaw/pyr/pbias/pconf/pyen`用于实车核对，任何处理值都不进入NMPC状态。

必须区分两种4 m：历史Mode 50使用STM32本地编码器目标28270 counts和距离减速，属于真正定距离；Mode72旧`ground-long-4m-compensated`是100 mm/s×40 s定时动作，401.5 cm只是该轮结果，日志`dtgt=dprog=0`。旧计时入口已经删除；新`ground-distance-4m`通过V1 `DISTANCE_MOVE_CMD(0x13)`把4000 mm和随机非零`motion_id`发给STM32，STM32按28268 counts本地闭环到点并`state=3`停车。重复帧不重置起点，取消后旧编号不能重新启动。

本版全量主机回归通过；Keil ARMCC5 Rebuild 0 Error/0 Warning，Code 25744/RO 1736/RW 396/ZI 4412，64个工程引用缺失0。当前HEX SHA-256为`1D817CE4D5BDD75CD7693B5DCDF7EB9A0B45C40597ACC1E18037C2CCCAC21237`。实车尚未验证新的距离消息和STM32处理后yaw接管，因此必须有人守住物理电源，先跑零速链路，再复位后落地4 m。

本轮部署与测试命令（RDK地址固定`192.168.1.204`）：

```powershell
scp ".\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_rdk_v1_active_mode72.hex" sunrise@192.168.1.204:/home/sunrise/
scp ".\tests\motor_four_speed_pid_imu\rdk\v1_active_link_test.py" ".\tests\motor_four_speed_pid_imu\rdk\processed_imu_yaw.py" sunrise@192.168.1.204:/home/sunrise/
```

```bash
sudo openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program /home/sunrise/motor_rdk_v1_active_mode72.hex verify reset exit"
python3 -m py_compile /home/sunrise/v1_active_link_test.py /home/sunrise/processed_imu_yaw.py
sudo python3 /home/sunrise/v1_active_link_test.py --stage zero --duration 12 --log /home/sunrise/mode72_distance_zero_1.log
```

`py_compile`成功时没有任何输出。零速结束后必须复位STM32，再放到至少5 m空旷直线、静止3秒，启动下列脚本后按PB3：

```bash
sudo python3 /home/sunrise/v1_active_link_test.py --stage ground-distance-4m --duration 30 --permit-motion --log /home/sunrise/mode72_distance_4m_processed_yaw_ground_1.log
```

终端应看到`phase=341`，最终由STM32主动打印距离完成并进入`state=3`；如果方向错误、单轮异常、明显冲线或横偏失控，立即按PB3或切断12 V电机动力。取回日志使用明确文件名，避免Windows目录末尾引号问题：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/mode72_distance_zero_1.log ".\tests\motor_four_speed_pid_imu\docs\mode72_distance_zero_1.log"
scp sunrise@192.168.1.204:/home/sunrise/mode72_distance_4m_processed_yaw_ground_1.log ".\tests\motor_four_speed_pid_imu\docs\mode72_distance_4m_processed_yaw_ground_1.log"
```

Mode72新增固定`ground-model-id-straight`直线辨识阶段：每段2秒，按100→200→300→200→100 mm/s运行，名义总路程约1.8 m，用于记录加速、巡航、降速和四轮/航向响应，不作为定距离精度验收。该脚本不开放自由速度参数；UART和电机执行层上限均为300 mm/s，301 mm/s在两层均被拒绝。五段全部使用现有S曲线，动作后持续至少1秒合法零命令，PB3/急停、双看门狗、堵转、IMU故障和PWM240限幅不变。Python阶段边界、C协议/执行层边界及全量历史主机回归全部通过；Keil ARMCC 5全量重建0 Error/0 Warning，Code 23528/RO 1688/RW 364/ZI 4236，HEX SHA-256`E29B97B8F0D9548F7F2AAFBF6DE375C16C9581FE083425D912D9BAD361D07ABB`。

Mode72现已把正常RDK线速度变化由每20 ms固定0.5 counts的线性斜坡改为独立限加速度/限加加速度S曲线：最大加速度60 counts/s²、最大jerk 300 counts/s³，100 mm/s约400 ms平滑到达14.134 counts/20 ms；正常零速度命令同样平滑减速。PB3/PB4/PB5、ESTOP、通信或运动看门狗、堵转、IMU故障仍绕过曲线立即PWM=0并清空曲线状态。RDK脚本即使较晚按PB3，也会在动作结束后继续发送至少1秒合法零速度，再故意停止运动帧验证200 ms看门狗。专项及全部历史主机回归通过；Keil全量重建0 Error/0 Warning，Code 23484/RO 1664/RW 364/ZI 4236；当前唯一HEX SHA-256为`2338D9DCCAD594750BF3CB7D3E866F850B58E44DB0F96F39E4B26CF01E42F9CC`，旧`8A6784...`不得继续用于S曲线验收，必须重刷后从架空零速开始。

S曲线新版架空零速已经通过。为减少重复测试，后续不再分别重跑三个旧低速阶段，而用一次固定`scurve-combined`架空组合动作：100 mm/s共4秒，每0.8秒依次直行、+5°/s左弧、直行、−5°/s右弧、直行，随后S曲线停车。组合架空和一次落地`ground-straight`通过后，进入无视觉模型相对位姿NMPC低速主动接管。

历史`ground-long-4m-compensated`是100 mm/s×40秒计时动作，物理401.5 cm但横移失败，已经封存并从CLI删除。其`hbase/htrim`从未进入NMPC状态，后续不得重新启用；当前只使用上方`ground-distance-4m`。

此前未接S曲线的`ground-straight`已由用户实测约19.5 cm（名义20 cm）；对应日志尚未出现在本地工作区，因此这里只记录人工距离，不把轮速、PWM、诊断或停车状态写成已验收结论。当前和后续Mode72/NMPC工作均不使用视觉；当前Mode72也还不是NMPC接管，只是受限V1速度/角速度主动链路。

堵转窗口修复版重新烧录后的零速及80 mm/s、1秒架空直线复验均通过。直线日志状态仅`1/2/4`，无`state=5～8`；最高目标11.30、最高实测速度13.00 counts/20 ms，最高PWM 74，最终四轮绝对累计计数`618/653/620/655`，诊断全0；停止运动帧后`cmage=254 ms`进入`state=4,lfault=2`且PWM全0。0→正速度边沿重置堵转窗口已经实车生效，200 ms运动看门狗未被削弱。当前仍禁止落地和NMPC接管；进入低速转弯前须先确认四轮物理方向均为前进。

架空左右弧均通过。`left-arc`的10个动作样本全部`wreq=10,yrt=1000,tl<tr`，最终绝对计数`454/785/445/797`、PWM峰值89；`right-arc`全部`wreq=-10,yrt=-1000,tl>tr`，最终绝对计数`801/416/795/426`、PWM峰值97。两次诊断全0，均由200 ms看门狗进入`state=4,lfault=2`且PWM全0，正负差速形成正确镜像。

后续改用肉眼更明显但固定受限的落地档位：`ground-straight`为100 mm/s×2秒，预计约20 cm；只有它通过后才允许`ground-left-arc/right-arc`的100 mm/s、±5°/s×3秒，预计约30 cm弧长和15°转角。脚本不开放自由速度参数，继续要求`--permit-motion`并检查动作所需总时长；包络边界与全量回归通过。STM32 HEX仍为`8A6784...`，无需重刷。

首次80 mm/s架空直线连续两次在`elapsed=1200 ms`误报`state=5`。第二次日志表明四轮已经按正确方向累计`9/9/9/10`计数，故障不是M1真实堵转：PB3后1秒零命令已经消耗旧600 ms窗口，非零斜坡只运行约200 ms便被拿去与完整窗口最低20计数门槛比较。修复版在合法RDK线速度由0变为正数时重新起算堵转窗口并清空该窗口进展；600 ms、10%和最低20计数判据均未改变。新增测试在旧代码稳定复现失败，修复后验证前580 ms不误报、完整600 ms真无计数仍进入`state=5`；全量历史主机回归通过。Keil重建0 Error/0 Warning，Code 23000/RO 1656/RW 364/ZI 4220，当前唯一HEX SHA-256为`8A6784077D134EB0CBEA64557D757DC2509E802BA528039484744393C1ECC210`。旧`A942...`和`1937...`全部废弃，必须重烧修复版并重新从架空零速开始验证。

本轮首次建立真正的RDK→STM32速度命令路径，但仍不是NMPC回原点测试。独立Mode72严格使用`docs/protocol.md`固定16字节V1帧和CRC-16/CCITT-FALSE；中断只收字节，主循环完成校验、重同步和业务处理。PB3启动前必须有状态为READY/RUNNING的合法心跳；启动后400 ms心跳看门狗、200 ms运动命令看门狗、RDK boot_id变化、急停帧、UART错误、接收溢出或非法运动命令都会清零四轮输出并锁止，恢复必须复位STM32。

当前临时运动包络只允许前进`0～100 mm/s`和`±5°/s`，禁止倒车与零线速原地旋转；STM32再次执行目标轮速、PI、PWM240、IMU、堵转和190秒硬超时。第一轮RDK脚本默认`--stage zero`，全程只发零速度；只有零速、PB3门控和断链停车全部通过后，才允许显式`--stage straight --permit-motion`执行80 mm/s、1秒的架空直行。进入运行短鸣200 ms，看门狗/故障锁止长鸣1200 ms。工程为`stm32_firmware/MDK-ARM/motor_rdk_v1_active_mode72.uvprojx`，HEX为`stm32_firmware/MDK-ARM/stm32_firmware/motor_rdk_v1_active_mode72.hex`；Keil 0 Error/0 Warning，Code 22776/RO 1656/RW 344/ZI 4224，SHA-256`A942BDE5EA5690EAB206D5DC727430C567ADEFCD410DD348B13DE2D69442412F`。工程62个引用、缺失0，新增协议/主动电机专项及全部历史主机回归通过。

首轮实车架空零速与断链锁止通过。用户确认PB3后短鸣、四轮完全无微动、结尾长鸣；日志中PB3后`state=2,phase=340`持续约1.55秒，`target/tl/tr/s1～s4/p1～p4/vreq/wreq`全部为0，`rxbad/i2c/gap/drop/uerr`全0。停止运动帧后`cmage=213 ms`进入`state=4,link=0,lfault=2`，四路PWM仍为0。PB3是在脚本启动约10.5秒后按下，因此本轮并非完整12秒已启动浸泡，但已覆盖零命令执行与运动指令看门狗；下一步只做同一已烧录HEX的80 mm/s、1秒架空直线。

## 第五十五轮：缩小半径的中速90°原弧返回`mode=71`

Mode 70实车安全完成，但前进/倒车中心编码器弧长约2048/2120 mm，稳定半径约1.32/1.36 m，路径过大；弱外轮M2前进PWM240为42/100帧、M4倒车为39/102帧。新Mode 71不继续提高外轮速度，而把基础30降到25 counts/20 ms（约177 mm/s）、角速度上限8提高到15°/s、差速上限仍为9，预计左右轮目标约19～31、稳定半径约0.65～0.8 m。phase330/331/332、90°目标、800 ms停车、30秒故障限时和所有安全停车保持不变。

工程为`stm32_firmware/MDK-ARM/motor_medium_tight_arc_90deg_return.uvprojx`，HEX为`stm32_firmware/MDK-ARM/stm32_firmware/motor_medium_tight_arc_90deg_return.hex`。全量主机回归通过；Keil 0 Error/0 Warning，Code 21752/RO 1584/RW 328/ZI 4144，SHA-256`63D2E3E2286C058B6E478E1CCECF841A973AD9032B9AD7B9E47B3A69D7C35A09`。RDK同时修复跨phase航向：优先使用连续`yaw`，不能把换向后清零的`arel`当作整段航向；Mode 70修复前错误输出`x=147,y=2728 mm`，修复回放为`x=-207,y=169 mm`。该值仍是无横向观测的轮速/IMU模型估计，不是物理位置真值，`allow=0`不变。

## 第五十四轮：中速90°左弧后沿原弧倒车返回`mode=70`

本轮用基础30 counts/20 ms、最大8°/s、差速上限9建立闭环模型验证：`phase=330`四轮前进并左转到相对+90°，全轮停车800 ms（`phase=331`），随后四轮倒车并以新的相对航向原点转−90°（`phase=332`），正常结束`state=3`。倒车段同时切换原始编码器符号、倒车差速映射和四轮反向前馈；RDK按编码器增量恢复速度正负号，中间停车速度强制清零。该动作不开放RDK控制权，`allow`必须始终为0；现有圆弧样本均为前进，倒车转向模型仍显示`mcal=0`。

工程为`stm32_firmware/MDK-ARM/motor_medium_arc_90deg_return.uvprojx`，HEX为`stm32_firmware/MDK-ARM/stm32_firmware/motor_medium_arc_90deg_return.hex`。全部主机回归通过；Keil ARMCC 5全量构建0 Error、0 Warning，Code 21748/RO 1584/RW 328/ZI 4144，SHA-256为`DCBAE1DCAC4429242DBF3FF8D58597A775A57B1F86D279E9D03FB47C708404C2`。30秒是故障硬限时，正常理论运动约23～25秒，不是30秒定时停车。

第一次必须整车唯一电源通电、四轮牢固架空时远程ST-Link烧录并启动，只检查四轮均前进且右侧快于左侧；1～2秒内按PB3急停并确认四轮完全停止。车身固定架空时IMU航向不会达到+90°，因此不能也不应等待它自动换向；倒车引脚/符号由主机自动测试覆盖。架空通过后才落地。落地时后轴中心放在预留约2.2 m×2.2 m无障碍区的一角，车头沿一条边，车辆左侧朝向空区；标记后轴中心起点及初始车头方向。结束后测量后轴中心相对起点的纵向/横向误差以及最终车头角误差。任一轮方向错误、未在中途停车、倒车向外扩大圆弧、接近障碍或25秒附近仍未完成，立即按PB3/PB4/PB5；按钮无效则切断整车唯一电源。

## 第五十二/五十三轮：高速左右30°圆弧半径/`B_eff`标定`mode=68/69`

低速与中速左右包络已写入RDK shadow，当前缺口是高速转向。Mode 68/69为严格镜像的左/右高速标定：基础轮速40 counts/20 ms（约283 mm/s）、目标±30°、1°完成容差、最大±8°/s、差速上限9，所以左/右目标始终在31～49之间，外轮不超过已通过直线测试的52。保留PWM240、600 ms堵转、板载IMU故障、按钮停车和12秒硬超时；左向使用`mode=68/phase=310`，右向使用`mode=69/phase=320`，不修改Mode 66/67。

左向工程/HEX：`stm32_firmware/MDK-ARM/motor_beff_high_left_30deg.uvprojx`和`stm32_firmware/MDK-ARM/stm32_firmware/motor_beff_high_left_30deg.hex`；右向工程/HEX：`stm32_firmware/MDK-ARM/motor_beff_high_right_30deg.uvprojx`和`stm32_firmware/MDK-ARM/stm32_firmware/motor_beff_high_right_30deg.hex`。新增高速左/右专项后全部独立回归通过；Keil ARMCC 5全量构建均0 Error、0 Warning，左向Code 21296/RO 1580/RW 340/ZI 4140、SHA-256`65228BA25E03BC321B83223FE0F3FEF5E6A8F4C29F6251EC000A8F1AFB9E9BB0`；右向Code 21304/RO 1580/RW 340/ZI 4140、SHA-256`A0CAF17A50802E519E0C1726FE6C29E98634C9DE4EAAD2C9D3E634E8DA0F3F92`。两工程均60个引用、缺失0。

左右两个HEX第一次操作都必须在整车唯一电源通电、四轮牢固架空时远程ST-Link烧录，不按PB3烧录。每个HEX架空后各启动一次：Mode 68必须四轮向前且右侧M2/M4快于左侧M1/M3；Mode 69必须四轮向前且左侧M1/M3快于右侧M2/M4。两者均应启动短鸣、第12秒故障长鸣并最终四轮完全停止。架空固定时预期`state=11`，不计算`B_eff`；任一方向或停车不符合均禁止该HEX落地。

落地时左右分别使用独立日志，每次都标记后轴中心起点，周围预留至少2 m无障碍区域。记录脚本启动并看到等待态后才按PB3；Mode 68应向左画大圆弧，Mode 69应向右画大圆弧，两者均在约29°自动停车和结束鸣笛。每次停稳后只量后轴中心起终点直线距离（弦长，cm或mm），不用车壳角点。任一轮不转/反转、PWM异响、明显小于预期半径、冲出区域或超过12秒未停，立即按PB3/PB4/PB5；按钮无法立即停车时切断整车唯一电源。

## 第五十一轮：中速右30°圆弧半径/`B_eff`标定`mode=67`

Mode 66中速左向已通过后，生成严格镜像的右向版本：基础30 counts/20 ms、目标−30°、1°完成容差、最大−8°/s、差速上限9、12秒故障硬限时，使用独立`mode=67、phase=300`；正常运行左侧快于右侧且四轮均前进。工程：`stm32_firmware/MDK-ARM/motor_beff_medium_right_30deg.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_beff_medium_right_30deg.hex`。

全部独立回归（含正负角、phase300、故障停车和人工yaw比例）通过；Keil ARMCC 5全量重建0 Error、0 Warning，Code 21292/RO 1580/RW 340/ZI 4140，工程60个引用缺失0；HEX SHA-256为`BC84FDEFBF9947109B356391FE63935A60AAFE34C1EBF8F6211D8C7909114D4F`。首次仍需整车唯一电源通电、四轮牢固架空时烧录并做12秒方向/停车检查；通过并复位后才允许落地。

落地RDK命令：

```bash
sudo python3 /home/sunrise/beff_calibration_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 15 --display-every 5 --expected-mode 67 --expected-phase 300 --output /home/sunrise/beff_medium_right_ground_1.log
```

必须看到四轮均前进、左侧快于右侧、车辆向右走弧线，并在接近−30°时自动`state=3`。实物已确认前后轴中心线距离为12.5 cm；该短基线可用作航向粗测，但端点和垂距误差会明显放大，优先使用与车身纵轴严格共线的更长延长线。前、后轮外廓宽均17.5 cm，胎宽均2.0 cm，所以前、后几何轮距均为15.5 cm。

首次落地4.64秒在`arel=-29.040°`正常`state=3`，左右编码器弧长1046.0/898.4 mm、中心972.2 mm，按IMU得`B_eff=291.2 mm`、编码器名义半径1918.2 mm；PWM仅M1瞬时一次240，诊断全0。后轴中心弦长845 mm，结合IMU得物理半径1685.2 mm和物理弧长854.1 mm，仅为编码器中心弧长的87.85%，表现为约12.15%的方向相关纵向滑移。该差异相较中速左向约1.82 m且弧长/弦长几乎闭合过大，需同固件第二次落地重复弦长后才能冻结右向参数；不重烧、不再架空，只复位并使用`beff_medium_right_ground_2.log`。

第二次4.68秒在`arel=-29.004°`正常完成，左右弧长1055.4/894.9 mm、中心975.1 mm，`B_eff=316.9 mm`、编码器名义半径1926.3 mm；弦长965 mm对应物理半径1926.8 mm和物理弧长975.4 mm，与编码器仅差0.02%，诊断全0。两次PWM均值和IMU角度相近，但`B_eff`相差8.8%、弦长相差120 mm，说明不能直接选一次作为常数。需补第三次`beff_medium_right_ground_3.log`：若接近第二次，则首次为异常滑移/标记离群；若接近首次，则按双状态滑移保留完整范围，不允许单半径NMPC接管。

第三次4.56秒在`arel=-29.018°`正常完成，左右弧长1021.1/879.8 mm、中心950.5 mm，`B_eff=279.1 mm`、编码器名义半径1876.7 mm；弦长825 mm对应物理半径1646.5 mm和物理弧长833.9 mm，只是编码器中心弧长的87.73%。PWM均值约205.2/94.6/199.5/92.7，最大240/144/226/139，诊断全0。三次IMU终角和编码器名义半径相对集中，但物理半径为1685/1927/1646 mm：两次出现约12.2%纵向滑移，一次基本无滑移，确认为右转接地状态可跳变，不能将第二次或其他单次当作唯一常数。当前右向标定只能记录`B_eff`中位数291.2 mm、实测范围279.1～316.9 mm，物理半径中位数1685 mm、实测范围1646～1927 mm；NMPC必须按不确定范围设计且继续`allow=0`，不做第四次同条件重复。

RDK有界NMPC shadow已同步这些结果：低速锚点约106.1 mm/s使用Mode 46/47的左`B_eff=352.7～416.6 mm`、右`361.3～369.4 mm`；中速锚点约212.2 mm/s使用Mode 66/67的左`280.9～281.7 mm`、右`279.1～316.9 mm`。两锚点之间按速度线性插值，低速纵向弦长口径不足时使用0.85～1.05保守包络；超出80～250 mm/s直接标记`mcal=0`并使用更宽未标定范围，不外推中速常数。优化代价取包络中最差情形；新增`gate`只表示观测条件是否就绪，`control_allowed`在shadow中无条件硬锁为0，即使伪造连续横向观测也不能获得控制权。专项、三分钟/tick回绕、三份日志回放及全部独立主机回归通过。

## 第五十轮：中速左30°圆弧半径/`B_eff`标定`mode=66`

低速Mode 46/47只覆盖基础15 counts/20 ms。Mode 66保持同一左转30°、1°完成容差、最大8°/s、差速上限9和全部停车保护，仅把基础速度提高到30；正常高速段左右目标约21/39，均在已验证范围内。使用独立`mode=66、phase=290`，12秒未到角进入`state=11`并统一停车，不修改Mode 46/47和Mode 65。

工程：`stm32_firmware/MDK-ARM/motor_beff_medium_left_30deg.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_beff_medium_left_30deg.hex`。标定脚本除原有左右轮弧长和`B_eff`外，新增中心弧长及按IMU转角计算的编码器名义中心半径；真实几何半径仍需量取后轴中心起终点弦长，不能拿编码器名义半径冒充物理半径。

全部独立回归和正式STM32主机回归通过；Keil ARMCC 5全量重建0 Error、0 Warning，Code 21284/RO 1580/RW 340/ZI 4140，工程60个引用缺失0；HEX SHA-256为`32B21C6AF17D4A00C1040CB4B1F42F08B7F4D92A3FEC89FE8A283435961BCA57`。首次必须在整车唯一电源正常接通且四轮牢固架空时烧录，并完成12秒方向/停车检查；架空固定时IMU无法到30°，预期以`state=11`超时停车，不计算标定值。架空通过并复位后才允许落地一次。

RDK落地记录命令：

```bash
sudo python3 /home/sunrise/beff_calibration_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 15 --display-every 5 --expected-mode 66 --expected-phase 290 --output /home/sunrise/beff_medium_left_ground_1.log
```

必须看到四轮均前进、右侧快于左侧、车体向左走弧线，并在约29°～30°自动`state=3`停车。测试前在地面标记后轴中心起点，结束后标记同一点终点并测两点直线距离（弦长，毫米）；结合日志IMU实际转角按`R=C/(2*sin(|yaw|/2))`计算物理半径。任何反转、剧烈抖动、某轮不转、驶出区域或12秒仍不停立即按PB3/PB4/PB5；无响应则切断整车唯一电源。

首次落地4.48秒正常`state=3`，IMU相对yaw为29.075°，编码器左/右弧长869.0/1011.9 mm、中心弧长940.5 mm，后轴中心起终点弦长实测932 mm；按IMU计算名义半径约1853 mm、弦长半径约1856 mm、`B_eff=281.7 mm`，PWM最大235且诊断全0。但用户随后用“斜边56 cm、垂直短边13.5 cm”得到约13.95°物理方向角；若该斜边确实与最终车身纵轴重合，则物理半径约3837 mm、物理`B_eff`约587 mm，与IMU结果严重冲突。因此本轮只能确认轮速、停车和弧长，禁止把半径/`B_eff`写入模型，也暂不生成右向版本。Mode 66未编译任何直线2°→4°、蟹行角或IMU横向修正宏，排除此前直线修正算法参与。

新增只读`rdk/manual_yaw_scale_monitor.py`：电机始终不启动，人工沿地面精确90°基准旋转整车；用开头/结尾各2.5秒yaw中位数计算IMU比例，并在任何`state=2`或诊断非零时拒绝结论。专项和全部独立回归通过。先完成正90°人工核验，再决定是修正物理测量方法还是标定IMU比例。

人工正90°核验已通过：15秒共151帧全部`state=1`，四路PWM始终为0；起始/结束2.5秒yaw中位数0.029°/90.011°，实测增量89.982°，建议比例1.000200，物理90°误差仅−0.018°；全部诊断为0。由此排除陀螺量程、8.75 mdps/LSB换算和积分时间导致的约2倍比例错误。Mode 66圆弧的29.075°与“56/13.5→13.95°”冲突应优先核对物理三角形端点是否确实定义最终车身纵轴；若端点正确，再调查仅在电机振动/动态转弯时产生的yaw误差，不能修改全局IMU比例。

Mode 66第二次落地4.44秒正常`state=3`，IMU终角29.010°，左右编码器弧长850.2/992.4 mm，中心921.3 mm；按IMU得`B_eff=280.9 mm`、名义半径1819.6 mm，与第一次`B_eff=281.7 mm`只差0.3%，控制/传感器重复性高。PWM最大235且无240样本，诊断全0。用户用12.5 cm斜边和5.3 cm垂直边得到物理25.09°，对应`B_eff≈324.8 mm`；该短基线与IMU仍差3.92°，暂不冻结模型。下一步不重复跑车，在保持终点姿态时用至少60 cm、优先100 cm且严格与车身纵轴共线的延长线测两端相对起始基准的垂直距离差，以降低端点/垂足误差。

2026-08-21纠正：前后轴中心线距离是12.5 cm；前、后轮外廓宽均17.5 cm且胎宽均2.0 cm，所以前、后几何轮距均为15.5 cm。上述“17.5 cm真实轴距”结论作废。91.2 cm后轴中心弦长/92.13 cm编码器弧长得到的28.276°仅保留为间接一致性估计，不再当作17.5 cm轴距的物理验证。Mode 66的`B_eff`约281 mm只作为当时左向速度/地面工况的经验响应包络，不是几何轮距，也不足以支持完整动力学NMPC接管。

## 第四十九轮：基础速度52+有界NMPC影子`mode=65`

Mode 64的ground_4/5/6稳态目标50时，各轮PWM均值约206～216；每轮100个稳态样本中PWM≥235最多2次，只有ground_6的M1/M3各出现1次240，存在小幅提速余量。Mode 65只把巡航基础速度50提高到52 counts/20 ms（约354→368 mm/s，+4%）；逐轮前馈预计约213～217，保留约20 PWM反馈/航向余量。55目标暂不使用，因为前馈已约224～227，比赛粗糙地面和差速时容易持续触顶。PWM硬上限仍240。

速度提高后按`v²`同步把减速区3000扩大到3300 counts，目标距离仍35338、最低可靠速度仍6、加速时间400 ms、编码器航向2°→4°、Mode 64滚转初始化修复及`aobs/aen=0`全部不变。新固件为独立Mode 65/phase280，不覆盖Mode 64。

Windows同时上传固件和RDK影子脚本：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_long_straight_5m_speed52_nmpc_shadow.hex" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\bounded_pose_nmpc_shadow.py" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\bounded_pose_nmpc_monitor.py" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" sunrise@192.168.1.204:/home/sunrise/
ssh sunrise@192.168.1.204
```

整车唯一电源保持接通，四轮牢固架空且不按PB3，烧录：

```bash
sudo openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program /home/sunrise/motor_long_straight_5m_speed52_nmpc_shadow.hex verify reset exit"
```

语法检查：

```bash
python3 -m py_compile /home/sunrise/bounded_pose_nmpc_shadow.py /home/sunrise/bounded_pose_nmpc_monitor.py /home/sunrise/speed_pid_monitor.py
```

放回地面、拿掉临时配重，左侧两轮贴5 m直线，静止至少3秒。先启动180秒影子监视，看到`state=1、allow=0`后按PB3一次：

```bash
sudo python3 /home/sunrise/bounded_pose_nmpc_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 180 --display-every 10 --output /home/sunrise/mode65_speed52_bounded_nmpc_shadow_ground_1.log
```

必须看到`mode=65、phase=280、target=5200、dtgt=35338、allow=0`。车辆自动停车后不要再次启动，保持原地直到180秒脚本结束。测量最终纵向距离、向左/右、左前/左后横移，并观察约第几秒由左转右。取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/mode65_speed52_bounded_nmpc_shadow_ground_1.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\mode65_speed52_bounded_nmpc_shadow_ground_1.log"
```

验收：运行段四轮稳态应接近52、持续PWM240样本占比不能明显增加、应自动`state=3`且纵向不过冲；RDK全程`allow=0`，运行时`active=1/stop=0`，停车后`freeze=not_running`。方向异常、异响、单轮不转或驶出区域立即按PB3/PB4/PB5；无响应则切断整车唯一电源。

首次落地实车已经完成：用户实测纵向约500 cm，左前/左后相对起始直线向车辆左侧4.7/5.0 cm，中心左移约4.85 cm、前后差0.3 cm，速度体感可接受。日志运动段15.94秒正常`state=3`，`dprog=35340/35338`，四轮稳态均值约52.17/52.09/52.26/52.08 counts/20 ms，全部诊断为0。稳态PWM均值M1～M4约224.8/223.7/220.9/221.0；480个轮样本中PWM=240共12次（2.5%），除M2一次连续200 ms外均为孤立100 ms触顶，没有持续饱和，但相较目标50余量已经明显缩小，因此冻结52为当前上限候选，不继续提高，粗糙场地仍需复核。RDK名义终点`x=4998,y=18 mm,yaw=4.334°`，物理横移约48.5 mm，说明无外部横向观测时模型只能给出同量级趋势而不能还原真实横移，`allow=0`保持正确。

本次取回文件只有116.1秒（tick 41702→157802），每100 ms连续一帧、`gap/drop/uerr/resets=0`，但不足180秒，不能宣称三分钟进程浸泡通过。优先等待原RDK脚本自然结束后重新取回同名文件；若远端也不足180秒，再单独做停车态180秒监视，无需重复5 m行驶。

第二次完整重测实车终点左前/左后向车辆左侧5/6 cm，中心左移5.5 cm；与第一次中心左移4.85 cm方向一致，中心幅值仅差0.65 cm。日志覆盖179.8秒、SPD4/RDKNMPC各1799帧且tick严格每100 ms递增，`gap/drop/uerr/resets=0`，180秒进程浸泡通过。第二次运动段15.92秒正常`state=3,dprog=35340`；四轮稳态均值约52.03/52.01/52.21/52.11，PWM均值225.8/224.2/222.3/221.5，484个轮样本中PWM=240共12次（约2.5%）、最长连续200 ms，诊断全0。两轮结果支持冻结速度52和当前距离/减速参数；仍禁止把RDK名义`y=16 mm`当作真实横移55 mm，NMPC继续`allow=0`。下一项进入中速左右30°圆弧半径和方向相关`B_eff`标定。

## RDK有界位姿NMPC影子与3分钟进程浸泡

保留Mode 64及其2°→4°编码器距离调度，不删除现有IMU横向影子字段。新增`rdk/bounded_pose_nmpc_shadow.py`作为另一条独立RDK影子链：使用STM32 `tick`、四轮速度和相对yaw做名义短段位姿与有限候选NMPC，输出有界车体`v/w`建议但绝不写UART。比赛场地约3 m×3 m、对角线约4.24 m，按5 m名义单段再加10%里程容差（5.5 m）设计；局部位置限幅±6 m、单段最长30秒，总里程限幅1000 m，并支持STM32 `uint32_t tick`回绕。每段封存后只清局部位置，不能把已经建立的蟹行航向重新定义为0°。

当前没有真实横向观测，模型置信度硬上限0.35且`control_allowed=0`。只有未来`yobs/yobs_tick`连续至少3帧且年龄≤500 ms，才可能达到0.70接管阈值；任何IMU/UART/编码器诊断故障或20～250 ms以外的时间间隔都给出零速度/零角速度建议和`stop=1`。这只是RDK建议层，正式接管仍必须完成V1协议、通信/运动看门狗和STM32安全门控。

Windows上传三个只读影子脚本：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\bounded_pose_nmpc_shadow.py" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\bounded_pose_nmpc_monitor.py" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" sunrise@192.168.1.204:/home/sunrise/
ssh sunrise@192.168.1.204
```

先做Python语法检查：

```bash
python3 -m py_compile /home/sunrise/bounded_pose_nmpc_shadow.py /home/sunrise/bounded_pose_nmpc_monitor.py /home/sunrise/speed_pid_monitor.py
```

3分钟UART+NMPC进程浸泡时保持Mode 64固件不变。车辆左侧两轮贴线、静止至少3秒；先启动脚本，看到`state=1、allow=0`后按PB3一次：

```bash
sudo python3 /home/sunrise/bounded_pose_nmpc_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 180 --display-every 10 --output /home/sunrise/mode64_bounded_nmpc_shadow_180s_1.log
```

车辆约16秒完成5 m并停车，剩余时间保持原地、不再次按PB3。该测试只验证RDK进程和UART连续3分钟，不能表述为电机连续运动3分钟。全程`allow=0`是当前无横向观测的正确结果；运动中应`active=1、stop=0`，停车后应`freeze=not_running`。异常时按PB3/PB4/PB5，不能停车则切断整车唯一电源。取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/mode64_bounded_nmpc_shadow_180s_1.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\mode64_bounded_nmpc_shadow_180s_1.log"
```

## 第四十八轮：启动前滚转初始化+慢校正影子`mode=64`

Mode 63五米仍向车辆右侧前6.6 cm、后5.8 cm，中心6.2 cm。有效巡航中`adir=-1/0/+1=19/42/62`，3～6秒方向正确，但6～12秒连续错误为+1，`vlat`再次触及±30 mm/s；三轴补偿仍未通过。随后30秒左右滚转标定中，`gry`对右抬/左抬分别积分约+32°/−36°，`acz`同步从约−1005 mg降到−870/−780 mg，方向、量级和回零趋势相符，因此不反转陀螺Y传播符号。

标定同时发现两个实现问题：停车态遥测`acx`读取了冻结的控制器副本，始终为25 mg；滚转估计在启动时被清零，且前3秒与侧滑积分一起冻结，到开放门控时才从运动中的X轴初始化。Mode 64改为实时输出板载IMU校准X轴；启动时把静止X轴基线转成滚转重力初值；前3秒和减速段只冻结侧滑基线/积分/建议角，滚转姿态仍由陀螺持续传播；加速度校正系数由0.01降到0.002，时间尺度约由1秒延长到5秒，减少把持续横向加速度学成倾斜。实际航向仍由编码器进度2°→4°执行，`aobs=0、aen=0`。

Windows上传并登录：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_long_straight_5m_imu_roll_initialized_shadow.hex" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" sunrise@192.168.1.204:/home/sunrise/
ssh sunrise@192.168.1.204
```

整车唯一电源保持接通，四轮牢固架空，不按PB3，烧录：

```bash
sudo openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program /home/sunrise/motor_long_straight_5m_imu_roll_initialized_shadow.hex verify reset exit"
```

烧录完成后放回地面、拿掉临时配重，左侧两轮贴5 m直线并静止至少3秒。先运行日志，看到等待态实时`acx`刷新后按PB3：

```bash
sudo python3 /home/sunrise/speed_pid_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 35 --display-every 10 --output /home/sunrise/long_straight_5m_mode64_imu_roll_initialized_shadow_ground_1.log
```

必须看到`mode=64、phase=270、aobs=0、aen=0、dtgt=35338`。前3秒`aobs=0、vlat=0`，但`gxl`应随`gry/acx`变化；3秒后才允许候选方向计时。自动停车后记录向左/右及前后横移。取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/long_straight_5m_mode64_imu_roll_initialized_shadow_ground_1.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\long_straight_5m_mode64_imu_roll_initialized_shadow_ground_1.log"
```

物理右偏时，6～12秒的候选`adir`必须由Mode 63的持续+1变成主要-1或0，且`vlat`不能长期顶住±30，才算本次初始化修复通过；否则继续保持无控制权。

## 第四十七轮：三轴滚转重力补偿影子`mode=63`

Mode 62实车5 m仍向车辆右侧横移前7.3 cm、后6.5 cm，中心约6.9 cm。日志虽证明`vlat`不再饱和，但物理右偏期间候选方向统计为`adir=-1`零次、`adir=+1`十六次、其余为0，方向验证失败，不能接管。本轮继续修IMU而不是删除：利用校准后的加速度X/Z和陀螺Y构成互补滚转观测，估计车身滚转造成的横向重力投影`gxl`，再从`acx`中同时扣除`gxl`和`v*omega`向心项。`vlat`仍采用0.8秒泄漏记忆并限幅±30 mm/s；`gxl`限幅±500 mg；编码器2°→4°进度调度独立执行，`aobs=0、aen=0`保证本轮IMU只观察、不改变电机。

阶段编号现已从`uint8_t`统一改为`uint16_t`，因此本轮使用`phase=260`不会回绕为4。`phase`是固定状态编号，不随运行时间递增；连续运行计时仍为`uint32_t`毫秒，编码器累计为`int32_t`，三分钟量级安全。

Windows上传并登录RDK：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_long_straight_5m_imu_roll_compensation_shadow.hex" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" sunrise@192.168.1.204:/home/sunrise/
ssh sunrise@192.168.1.204
```

整车唯一电源保持接通，四轮牢固架空且不要按PB3，然后烧录：

```bash
sudo openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program /home/sunrise/motor_long_straight_5m_imu_roll_compensation_shadow.hex verify reset exit"
```

看到`verified`和`shutdown command invoked`后放回地面，拿掉临时配重。让左侧两轮贴5 m直线，车头前方至少留6 m，整车静止至少3秒。先启动日志，确认等待态持续刷新，再按PB3一次：

```bash
sudo python3 /home/sunrise/speed_pid_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 35 --display-every 10 --output /home/sunrise/long_straight_5m_mode63_imu_roll_compensation_shadow_ground_1.log
```

必须看到`mode=63、phase=260、aobs=0、aen=0、dtgt=35338`。运行结束蜂鸣后确认`state=3`和四路PWM为0，再测左前、左后相对起始直线向左或向右多少厘米。取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/long_straight_5m_mode63_imu_roll_compensation_shadow_ground_1.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\long_straight_5m_mode63_imu_roll_compensation_shadow_ground_1.log"
```

本轮重点核对`acz`（竖直加速度）、`gry`（滚转角速度）、`gxl`（估计的横向重力投影）、`vlat/adir/aconf`。若实车仍向右，候选`adir`应主要为-1；若仍主要为+1，则三轴补偿也未通过，继续分析原始时序，绝不恢复横向IMU控制权。

## 第四十六轮：IMU横向慢基线+短记忆修复影子`mode=62`

Mode 54～61多轮证明旧横向观测会在物理右偏时错误输出正`vlat`并饱和。Mode 62不反转符号，而是修复产生假趋势的机制：运行中以0.013/周期有界跟踪慢变横滚重力基线，偏差超过120 mg时禁止跟踪；横向泄漏积分记忆由8秒缩为0.8秒、限幅由±50降为±30 mm/s。修复后的`adir/aconf`继续记录，但`aobs=0、aen=0`表示尚未通过物理方向验证、绝不接管。实际航向仍由独立编码器进度按7500～22000 counts从2°增加到4°，IMU yaw双环和全部保护不变。

Windows上传：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_long_straight_5m_imu_lateral_repair_shadow.hex" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" sunrise@192.168.1.204:/home/sunrise/
ssh sunrise@192.168.1.204
```

整车唯一电源保持接通，四轮牢固架空且不要按PB3，烧录：

```bash
sudo openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program /home/sunrise/motor_long_straight_5m_imu_lateral_repair_shadow.hex verify reset exit"
```

放回地面，左侧两轮贴5 m直线并静止至少3秒。先运行日志，看到等待状态后按PB3：

```bash
sudo python3 /home/sunrise/speed_pid_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 35 --display-every 10 --output /home/sunrise/long_straight_5m_mode62_imu_lateral_repair_shadow_ground_1.log
```

必须看到`mode=62、phase=250、aobs=0、aen=0、dtgt=35338`。停车后记录物理左右方向、前后横移和明显开始偏移的位置。取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/long_straight_5m_mode62_imu_lateral_repair_shadow_ground_1.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\long_straight_5m_mode62_imu_lateral_repair_shadow_ground_1.log"
```

验收重点不是本轮横移立刻变小，而是物理右偏时修正版`adir`应主要为-1、`vlat`不得长期顶住±30；物理方向验证前禁止恢复IMU横向接管。

## 第四十五轮：5 m编码器进度下限+IMU单向增强`mode=61`

Mode 60实车纵向正常，但最终向车辆右侧横移前/后11.8/10.8 cm。日志证明板载IMU横向泄漏积分约6.2秒后发生与实车相反的符号翻转，把建议航向从2°错误撤到1°。Mode 61不再允许这种反向撤销：前7500 counts严格保持2°；7500～22000 counts由四编码器实际进度把航向安全下限线性增加到4°；IMU确认持续右滑时仍可提前增加，但错误“左滑”不能低于该下限。4°上限、前3秒冻结、减速段观测冻结、末端差速衰减、最低轮速6、PWM240及全部停车保护不变。

Windows PowerShell上传并连接RDK：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_long_straight_5m_sideslip_distance_floor_active.hex" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" sunrise@192.168.1.204:/home/sunrise/
ssh sunrise@192.168.1.204
```

整车唯一电源保持接通，把四轮牢固架空，不要按PB3，然后烧录：

```bash
sudo openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program /home/sunrise/motor_long_straight_5m_sideslip_distance_floor_active.hex verify reset exit"
```

看到`verified`和`shutdown command invoked`后，将车放回地面，拿掉临时配重；左侧前后轮贴5 m基准线，车头前方至少留6 m无遮挡空间，静止至少3秒。先运行监视器，确认有等待状态输出后再按PB3一次：

```bash
sudo python3 /home/sunrise/speed_pid_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 35 --display-every 10 --output /home/sunrise/long_straight_5m_mode61_distance_floor_no_weight_ground_1.log
```

正常必须看到`mode=61、phase=240、aen=1、dtgt=35338`；运行中`asug/atgt`不得低于2°，进度到22000 counts后应为4°，最终应自动`state=3`。测量纵向距离以及左前、左后轮相对起始直线的横移，并明确记录向左或向右。取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/long_straight_5m_mode61_distance_floor_no_weight_ground_1.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\long_straight_5m_mode61_distance_floor_no_weight_ground_1.log"
```

任何方向突变、异响、轮子不转、驶出安全区或数据停止刷新：先按PB3/PB4/PB5；按钮不能立即停车时切断整车唯一电源。

## 第四十四轮：5 m持续侧滑接管验证`mode=60`

视觉接入按用户决定暂停。本轮沿用Mode 58已经实测右偏仅1.85 cm的4.0°持续侧滑接管，不使用Mode 59已经确认过补偿的4.5°。仅把目标改为35338 counts（约5 m）并把硬超时改为30秒；其余速度、S形、确认、斜率、末端和保护不变。

测试前先在运行相机launch的终端按`Ctrl+C`，确认MIPI节点退出，避免无关相机负载影响本轮。Windows上传：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_long_straight_5m_sideslip_persistent_active.hex" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" sunrise@192.168.1.204:/home/sunrise/
ssh sunrise@192.168.1.204
```

整车唯一电源保持接通，四轮牢固架空且不要按PB3，烧录：

```bash
sudo openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program /home/sunrise/motor_long_straight_5m_sideslip_persistent_active.hex verify reset exit"
```

烧录成功后放回地面、保持无300 g临时配重、左侧前后轮贴5 m直线并静止至少3秒。先启动记录，再按PB3：

```bash
sudo python3 /home/sunrise/speed_pid_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 35 --display-every 10 --output /home/sunrise/long_straight_5m_mode60_active_4deg_no_weight_ground_1.log
```

正常应显示`mode=60、phase=230、aen=1`，目标`dtgt=35338`，自动完成应为`state=3`。记录实际纵向距离、左前/左后轮横移、约何时开始偏以及是否先右后左。Windows取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/long_straight_5m_mode60_active_4deg_no_weight_ground_1.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\long_straight_5m_mode60_active_4deg_no_weight_ground_1.log"
```

异常时先按PB3/PB4/PB5，按钮不能立即停车时切断整车唯一电源。

## RDK短时侧滑预测控制影子监视

`rdk/adaptive_sideslip_mpc.py`利用RDK算力每100 ms进行2秒预测并输出`RDKMPC`建议角；它不向STM32写入任何数据。当前先与Mode 59同时运行：STM32仍按自身4.5°上限安全执行，RDK只生成对照建议。

Windows PowerShell上传三个脚本：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\adaptive_sideslip_mpc.py" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\adaptive_sideslip_mpc_monitor.py" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" sunrise@192.168.1.204:/home/sunrise/
```

已经烧录Mode 59时，无需再开普通`speed_pid_monitor.py`，因为串口只能由一个进程占用。放稳并静止至少3秒后运行：

```bash
sudo python3 /home/sunrise/adaptive_sideslip_mpc_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 30 --display-every 10 --output /home/sunrise/long_straight_4m_mode59_rdk_mpc_shadow_no_weight_ground_1.log
```

看到`RDKMPC`和等待状态后按PB3。`href`是RDK建议航向mdeg，`yest`是左正右负的短时横移估计mm，`conf=1000`表示当前估计置信度有效，`active=0`表示影子计算冻结；这些字段都不会改变STM32控制。停车后记录两前后轮横移并取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/long_straight_4m_mode59_rdk_mpc_shadow_no_weight_ground_1.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\long_straight_4m_mode59_rdk_mpc_shadow_no_weight_ground_1.log"
```

纯白无特征地面上`yest`不是绝对横移真值；本轮只比较RDK建议角方向、斜率、稳定性及其与物理结果的相关性。异常停车方法仍由STM32执行：先按PB3/PB4/PB5，失效时切断整车唯一电源。

## 第四十三轮：持续侧滑上限4.5°`mode=59`

按用户要求把建议航向上限从4.0°增至4.5°，但保留0.4°/s斜率，所以从4.0°继续到4.5°至少需要1.25秒；阈值、500 ms确认、前3秒冻结、减速冻结、末端目标≥6和全部保护均不变。Mode 58仍完整保留，Mode 59只做一轮过补偿边界测试。

Windows PowerShell上传后连接RDK：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_long_straight_4m_sideslip_persistent_active_4p5deg.hex" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" sunrise@192.168.1.204:/home/sunrise/
ssh sunrise@192.168.1.204
```

整车唯一电源保持接通，四轮牢固架空且不要按PB3，执行烧录：

```bash
sudo openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program /home/sunrise/motor_long_straight_4m_sideslip_persistent_active_4p5deg.hex verify reset exit"
```

烧录成功后放回地面、保持无300 g临时配重、左侧前后轮贴4 m直线，静止至少3秒。先启动日志，再按PB3：

```bash
sudo python3 /home/sunrise/speed_pid_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 30 --display-every 10 --output /home/sunrise/long_straight_4m_mode59_active_4p5deg_no_weight_ground_1.log
```

应显示`mode=59、phase=220、aen=1`；右滑持续时`atgt=asug`可由2°逐渐增加，最大只能4500 mdeg。停车后记录左前/左后轮横移、6～7秒附近轨迹以及是否出现先右后左。取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/long_straight_4m_mode59_active_4p5deg_no_weight_ground_1.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\long_straight_4m_mode59_active_4p5deg_no_weight_ground_1.log"
```

若车辆跨为持续明显左偏、突然转向、异响或离开安全区域，立即按PB3/PB4/PB5；按钮不能立即停车时切断整车唯一电源。明显左偏时不再继续增大上限，退回Mode 58。

## 第四十二轮：持续侧滑建议角接管`mode=58`

Mode 57影子测试在物理右漂前正确输出`adir=-1`，连续500 ms确认后才把建议角从2°平滑提高，减速前约3.99°；四轮、航向、末端速度和全部诊断正常。Mode 58首次允许这套已经验证的建议角接管：遥测为`mode=58、phase=210、aen=1`，运行中`atgt`应与`asug`相同。本轮仍不使用外部标识、视觉或新增传感器。

首次接管实车正常完成：左前/左后轮向右2.0/1.7 cm，中心1.85 cm，较上一轮影子模式9.5 cm减少约80.5%；约6～7秒仍可见开始右移。4.3秒完成500 ms确认并接管，6～7秒目标由2.57°升至2.97°，9.6秒到4°上限；航向平均跟踪误差约0.19°，末端两侧目标最低6且诊断全0。由于未接管的固定2°重复结果本身曾为5.85/9.5 cm，暂不继续增益调参；保持同一固件、无配重和同摆法再复测两轮。

Windows PowerShell上传：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_long_straight_4m_sideslip_persistent_active.hex" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" sunrise@192.168.1.204:/home/sunrise/
ssh sunrise@192.168.1.204
```

烧录时保持整车唯一电源接通，四轮牢固架空且不要按PB3：

```bash
sudo openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program /home/sunrise/motor_long_straight_4m_sideslip_persistent_active.hex verify reset exit"
```

烧录成功后放回地面、保持无300 g临时配重、左侧前后轮贴4 m直线，并静止至少3秒。启动监视后再按一次PB3：

```bash
sudo python3 /home/sunrise/speed_pid_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 30 --display-every 10 --output /home/sunrise/long_straight_4m_mode58_persistent_active_no_weight_ground_1.log
```

首次接管必须全程有人贴近PB3但不要跟着车踩线。起步前3秒应保持`atgt=asug=2000`；右滑确认后两者才一起缓慢增加，任何一次变化不应突跳。正常自动停车后记录左前/左后轮横移和明显偏移出现距离。Windows取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/long_straight_4m_mode58_persistent_active_no_weight_ground_1.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\long_straight_4m_mode58_persistent_active_no_weight_ground_1.log"
```

如果车辆在中段突然明显左转/右转、`atgt`与`asug`不一致、建议角突跳、任一侧目标低于6、轮子异响或偏出安全区域，立即按PB3/PB4/PB5；按钮不能立即停车时切断整车唯一电源。

## 第四十一轮：持续侧滑计时器影子验证`mode=57`

Mode 56无配重实测左前/左后轮向车辆右侧移动6.3/5.4 cm，中心右移5.85 cm；前后只差0.9 cm，仍是近似平行侧滑。日志中物理约6.3～7.0秒开始右漂时，航向和四轮速度均稳定，但`vlat`同步从约-7降至-31 mm/s。因此Mode 57不再把瞬时横向速度直接换算为航向角，而是使用持续侧滑计时器：

- 实际目标仍固定`atgt=2000 mdeg`，`aen=0`，本轮不会接管电机控制。
- `|vlat|>12 mm/s`且方向连续一致时开始计时；持续500 ms后才改变建议角。
- 右滑对应`adir=-1`并增加建议左航向；左滑对应`adir=1`并减小建议角。
- `aconf`为连续确认时间，最大显示500 ms；建议角限制在1°～4°，最大变化0.4°/s。
- 前3秒和距离减速阶段冻结观测/调整；末端航向差速继续在规划速度12降至6时衰减到0，两侧目标不低于6。

Windows PowerShell上传固件和监视脚本：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_long_straight_4m_sideslip_persistent_shadow.hex" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" sunrise@192.168.1.204:/home/sunrise/
ssh sunrise@192.168.1.204
```

烧录时整车唯一电源保持接通，四轮牢固架空且不要按PB3：

```bash
sudo openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 1000" -c "program /home/sunrise/motor_long_straight_4m_sideslip_persistent_shadow.hex verify reset exit"
```

烧录成功后把车放回地面、拿掉临时300 g配重，车身对齐4 m直线并完全静止至少3秒。先运行监视脚本，看到等待状态后再按一次PB3：

```bash
sudo python3 /home/sunrise/speed_pid_monitor.py --port /dev/ttyS1 --baud 115200 --seconds 30 --display-every 10 --output /home/sunrise/long_straight_4m_mode57_persistent_shadow_no_weight_ground_1.log
```

正常遥测应为`mode=57、phase=200、aen=0、atgt=2000`。车辆开始右漂后，预期先出现`adir=-1`，随后`aconf`从0增加到500；只有确认完成后`asug`才应从2000缓慢上升。正常结束应鸣叫并显示`state=3`。测量左前、左后轮相对起点线的横向偏移，然后在Windows PowerShell取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/long_straight_4m_mode57_persistent_shadow_no_weight_ground_1.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\long_straight_4m_mode57_persistent_shadow_no_weight_ground_1.log"
```

本轮只判断计时方向、确认时刻和建议角是否合理。若`adir`方向与肉眼侧滑相反、静止/直行前段就长期`aconf=500`、`asug`突然跳变或顶到边界，禁止制作接管版。任一异常先按PB3/PB4/PB5停车；若按钮无法立即停车，切断整车唯一电源。

## 第三十八轮：板载IMU横向侧滑影子观测`mode=54`

- 不增加外接传感器，只使用板载LSM6DS3TR-C的车辆左向`+X`加速度、Z轴yaw角速度和四编码器纵向速度。
- 实际航向目标始终保持`atgt=2000 mdeg`；观测器只输出`acx`（左向加速度）、`bx`（静止偏置）、`rx`（扣除偏置和`v*omega`后的滤波残差）、`vlat`（左正右负横向速度估计）、`beta`（侧滑角）、`asug`（建议航向）、`aobs`（有效观测）、`aen=0`（未接管）。
- 按PB3前必须静止等待至少3秒，让横向偏置收敛。运行中如果车辆肉眼向右滑，预期`vlat/beta`主要为负、`asug`逐步高于2000；若符号相反、建议角长期顶1000/4000或静止偏置明显漂移，禁止烧录Mode 55。
- Mode 55只比Mode 54多`aen=1`并让建议角在1°～4°、最大0.5°/s范围内接管；其HEX已经预构建，但必须等Mode 54日志审查通过后使用。

Windows PowerShell上传影子固件和监视脚本：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_long_straight_4m_sideslip_shadow.hex" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" sunrise@192.168.1.204:/home/sunrise/
ssh sunrise@192.168.1.204
```

RDK烧录时整车保持唯一电源供电，四轮牢固离地且不要按PB3：

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/motor_long_straight_4m_sideslip_shadow.hex verify reset exit"
```

放回地面并对齐4 m人工参考线，车身保持静止至少3秒。先启动监视，再按PB3：

```bash
sudo python3 /home/sunrise/speed_pid_monitor.py \
  --port /dev/ttyS1 \
  --baud 115200 \
  --seconds 30 \
  --display-every 10 \
  --output /home/sunrise/long_straight_4m_sideslip_shadow_ground_1.log
```

正常结束应鸣600 ms并显示`state=3、mode=54、phase=170、aen=0、atgt=2000`。记录左前/左后轮相对起点线的终点横移，然后在Windows取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/long_straight_4m_sideslip_shadow_ground_1.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\long_straight_4m_sideslip_shadow_ground_1.log"
```

任一轮反转、异响、不转、偏出安全区域或程序无响应时先按PB3/PB4/PB5；若不能立即停车，切断整车唯一电源。Mode 54/55均保留PWM240、600 ms逐轮堵转、IMU故障、按钮和25秒超时停车。

## 第二十四轮：四轮正反向稳态前馈辨识`mode=40`

- 本轮辨识HEX和原始结果已保留；Keil工程配置在完成辨识后顺序升级为下一轮`motor_feedforward_validation.uvprojx`，如需重跑辨识必须恢复`SPEED_PID_IDENTIFICATION_VARIANT/mode=40`，不得拿验证序列重新拟合。
- HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_feedforward_identification.hex`。
- 四轮同时按PWM `80/100/120/140/160/180/200/220/240`各运行1000 ms；先前进，四轮PWM及方向脚全零800 ms，再按相同阶梯倒车，正常约18.8秒完成并进入`state=3`。
- `phase=40/41/42`分别表示前进辨识、换向停机、倒车辨识。该模式是开环稳态辨识，不运行轮速PI和yaw闭环，但板载IMU故障、PB3再次按下、PB4/PB5、25秒硬限时及高PWM无编码器反馈停车仍有效。
- PWM不超过120时，无运动作为静摩擦阈值数据并进入下一档；PWM高于120后任一主动轮600 ms没有最低反馈仍按M1～M4堵转状态统一停车。禁止为获得数据删除此保护。
- RDK脚本`rdk/feedforward_identification_monitor.py`保留完整100 ms日志、低频显示，并按每档后500 ms稳态样本分别拟合M1～M4正反向PWM域`kS/kV`。当前硬件没有专用电流检测通道，PC3电池ADC也没有完成实物校准，因此本阶段明确不辨识电流、不生成电压模型、不启用电池电压补偿。`kA`后续单独辨识。

Windows PowerShell上传到当前RDK地址：

```powershell
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_feedforward_identification.hex" sunrise@192.168.1.204:/home/sunrise/
scp "G:\rescue robot\tests\motor_four_speed_pid_imu\rdk\feedforward_identification_monitor.py" sunrise@192.168.1.204:/home/sunrise/
ssh sunrise@192.168.1.204
```

RDK烧录命令（先断开12 V电机动力）：

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/motor_feedforward_identification.hex verify reset exit"
```

烧录完成后恢复电机动力。第一次必须架空，仅确认`mode=40`、方向、阶梯、800 ms全停换向和最终停车；架空数据不得作为最终前馈。架空通过后，把车放在至少3 m的平直区域，车头和车尾都留出安全空间后执行：

```bash
sudo python3 /home/sunrise/feedforward_identification_monitor.py \
  --port /dev/ttyS1 \
  --baud 115200 \
  --seconds 35 \
  --display-every 10 \
  --output /home/sunrise/feedforward_identification.log \
  --result /home/sunrise/feedforward_coefficients.json
```

按PB3开始；发现方向错误、异响、车轮不转、撞障碍或偏离测试区时先按PB3/PB4/PB5，若无响应立即切断12 V电机动力。测试完成后把两个结果取回：

```powershell
scp sunrise@192.168.1.204:/home/sunrise/feedforward_identification.log "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\"
scp sunrise@192.168.1.204:/home/sunrise/feedforward_coefficients.json "G:\rescue robot\tests\motor_four_speed_pid_imu\docs\"
```

落地辨识已在`elapsed=18800 ms,state=3`正常完成，800 ms换向全停以及最终PWM全零均成立，I2C、采样间隙、UART和编码器非法跳变诊断为0。PWM 80～220每个方向各有8个有效稳态点，四轮拟合`R²=0.9970～0.9994`；PWM240仅保留为安全上限，不进入拟合。冻结的PWM域系数如下：

| 轮 | 前进 kS | 前进 kV | 后退 kS | 后退 kV |
|---|---:|---:|---:|---:|
| M1 | 36.458111 | 3.427680 | 46.813723 | 3.165223 |
| M2 | 37.745212 | 3.383716 | 43.373524 | 3.248331 |
| M3 | 36.416105 | 3.431538 | 45.730343 | 3.181378 |
| M4 | 38.487232 | 3.374063 | 44.959423 | 3.195151 |

## 第二十五轮：纯PWM前馈分档验证`mode=41`

- 工程：`stm32_firmware/MDK-ARM/motor_feedforward_validation.uvprojx`。
- HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_feedforward_validation.hex`。
- `phase=50/51/52`分别为前进验证、全停换向、倒车验证；正反向都依次运行15、30、50 counts/20 ms，每档1500 ms，中间强制PWM和方向脚全零800 ms。
- 本轮明确绕过PI，遥测显示`kp=0,ki=0`。四轮按各自方向系数直接计算PWM；预期前进三档分别为`88/89/88/89`、`139/139/139/140`、`208/207/208/207`，倒车为`94/92/93/93`、`142/141/141/141`、`205/206/205/205`。
- PWM硬限幅240、PB3/PB4/PB5停车、板载IMU故障停车、600 ms逐轮堵转和11秒硬限时保持有效。
- 第一次只架空验证方向、档位、换向死区、PWM和保护；架空转速不得用于判定落地模型精度。架空通过后才进入下一步落地低/中/高速误差验证。
- 主机全部回归通过；Keil ARM Compiler 5.06 update 5全量构建0 Error、0 Warning，Code 19636、RO-data 1544、RW-data 320、ZI-data 3768；HEX SHA-256为`273CA58815F109878F904E39B69ED030F84E60A0EEF941FF6164B5A1850E8F3D`。

架空实车已经通过：`state=1→2→3`、`phase=50→51→52`，六档四轮PWM与计算值完全一致；`phase=51`连续8个100 ms窗口PWM全零；前进原始编码器符号`-/+/-/+`、倒车`+/-/+/-`；9800 ms正常停车且全部诊断字段为0。架空转速未用于修改落地参数。

落地验证也已通过。前进三档稳态误差约为-10%～-4.2%，倒车约为-6.2%～+5.8%，同档四轮最大差不超过0.37 count/20 ms，适合作为闭环前馈基值但不能替代PI。用户观察最终倒退越过起点约5.5 cm；日志表明PWM切零时车仍以约47 counts/20 ms倒退，而且`state=3`后测试任务不再采集停车滑行。该现象归因于最高档直接切零后的惯性滑行，不写成固定距离补偿，后续由S形减速和距离制动处理。

## 第二十六轮：逐轮前馈＋固定PI基线`mode=42`

- 当时工程配置为`motor_feedforward_pi_validation.uvprojx`，完成后顺序升级为Mode 43工程；Mode 42 HEX仍保留为`stm32_firmware/MDK-ARM/stm32_firmware/motor_feedforward_pi_validation.hex`。
- 每轮使用各自正反向`kS+kV`作为基值，再叠加已冻结的`Kp=2.0、Ki=4.0、Kd=0`轮速PI；修正限幅±80、积分限幅±100、最终PWM硬上限240。此轮先取得固定参数基线，只有实车仍存在有规律的分档残差时才进入受限自适应PI。
- `phase=60/61/62`分别为前进、PWM与方向脚全零800 ms、倒车。正反向目标均为`15→30→50→30→15 counts/20 ms`，每档1200 ms；从15档停车，避免重复`mode=41`由50档直接切零造成的明显自由滑行。正常约12.8秒进入`state=3`，16秒为硬限时。
- 第一轮必须四轮架空并固定车架，只检查方向、分档、换向全停、反馈不发散和最终停车。整车只有一个电源，烧录时保持整车通电，但不得按PB3，四轮必须离地且有人守住物理总电源。
- 架空通过后在当前地面建立落地基线；比赛场地预计更粗糙，因此当前`kS`不能直接冻结为比赛条件。之后必须在材质和粗糙度更接近比赛场地的表面重复测试，重点检查正反向15档起步后600 ms内四轮均有持续编码器进展、无`state=5～8`堵转、PI无需长期顶到PWM240。
- 粗糙场地若起步失败，保留日志分析前馈余量、PI修正和测速量化；不得以删除600 ms堵转、提高PWM上限或无条件固定Boost来通过测试。

主机专项及全部历史回归通过。Keil ARM Compiler 5.06 update 5构建0 Error、0 Warning；Code 19980、RO-data 1552、RW-data 320、ZI-data 3768；HEX SHA-256为`7751E3FAD7F6C80AD76A9C5CFBD367BC3663A1205A1B17A5FEEEC4F1FC8951D2`。实车尚未验证。

架空安全验证已经通过：12800 ms正常进入`state=3`，阶段严格为`60→61→62`；`phase=61`连续8条100 ms遥测四轮PWM为0，正反编码器符号正确，运行PWM范围74～218且无饱和，全部诊断字段为0。倒车首次15档架空末段仍约20～21 counts/20 ms，作为无负载起步超调记录，不据此调参；当前下一项是同一固件在当前地面建立负载基线。

当前地面负载基线已经完成：状态和安全诊断全部正常，仅50档阶跃瞬态有2条PWM240记录。前进至倒车起点实际约8441 counts，倒车至完成约9005 counts，编码器已记录净多退约565 counts（约8.1 cm），用户实测约10 cm。随后定位到分档/换向时编码器基准已重置但采样时间未重置，倒车首样本错误使用约820 ms的`dt`，速度被严重低估并使PI瞬时加力；该缺陷已在下一版修复，禁止做固定10 cm补偿。粗糙场地当前无法准备，标记为比赛参数冻结前补测。

## 第二十七轮：低速混合测速与采样时间修复`mode=43`

- 当时工程配置完成后已顺序升级为Mode 44；Mode 43 HEX保留为`stm32_firmware/MDK-ARM/stm32_firmware/motor_hybrid_speed_validation.hex`。
- `phase=70/71/72`对应前进、全停800 ms、倒车；每个方向依次为`15→6→3→2→1→0 counts/20 ms`，每档1500 ms，正常18.8秒完成，23秒硬限时。
- 混合测速阈值3计数，低速累计窗口最大100 ms，无运动200 ms强制归零；`s1～s4`为混合速度，`sr1～sr4`为原始20 ms速度。
- 每次分档和换向同时重置编码器与控制采样时间，直接验证Mode 42倒车起步加力问题是否消失。PWM240、PI限幅、按钮、板载IMU和600 ms堵转保护均不改变。
- 主机专项及全部历史回归通过；Keil 0 Error、0 Warning，Code 20580、RO-data 1608、RW-data 320、ZI-data 3960；HEX SHA-256为`02FADA6FD2490437D00C3C087F5D3F78C16C768B3255E64A06BD44A21A96FB38`。

Mode 43实际在当前地面运行而非架空：15、6、3档均能运动，3档混合速度约2.2～2.5；进入2档后四轮全部停转，600 ms后正确进入`state=5`并统一停车。由此排除2和1档作为当前地面可靠命令，不放宽堵转保护。

## 第二十八轮：混合测速安全下限`mode=44`

- 工程：`stm32_firmware/MDK-ARM/motor_hybrid_speed_safe_validation.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_hybrid_speed_safe_validation.hex`。
- 正反向均为`15→6→3→0`，每档1500 ms，phase80/81/82，中间全停800 ms，正常12.8秒，17秒硬限时。
- 当前地面3档只是最低候选；比赛粗糙场地未验证，正式最小速度不得冻结为3。
- 主机及历史回归通过；Keil 0 Error、0 Warning，Code 20580、RO-data 1600、RW-data 320、ZI-data 3960；HEX SHA-256为`D66E82821E6AB3763884DFEB4BEF78C4BEA50D42100B08FA87F00DAE3F9F48C1`。

架空完整验证已经通过：12800 ms正常`state=3`，phase80/81/82、800 ms全停、正反方向和最终PWM0均正确；3档正反持续转动，0档约200 ms混合速度归零，PWM范围33～94且所有诊断为0。倒车首个15档没有异常PWM冲高，确认换向采样时间修复有效。当前下一项为同固件当前地面完整验证。

当前地面完整验证也已通过安全流程。15/6档正反均可持续；3档前进仅约1.8～1.95、倒车约3.0～3.2，属于方向相关的机械死区边缘。最终编码器净多退约129 counts（约1.8 cm），用户实测约3 cm；0档已保持静止，因此不属于切零滑行。当前地面正式规划最低速度取6，3只保留为观测数据，禁止固定补偿3 cm。混合测速阶段完成，下一项进入S形规划。

## 第二十九轮：S形规划＋双向30 cm距离闭环`mode=45`

- 工程：`stm32_firmware/MDK-ARM/motor_s_curve_distance_30cm_return.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_s_curve_distance_30cm_return.hex`。
- 动作固定为前进30 cm（2100 counts）—PWM和方向脚全零800 ms—倒车30 cm（重新独立计2100 counts）；`phase=90/91/92`，正常到点`state=3`，20秒为故障硬限时。
- 每段从已验证的可靠下限6 counts/20 ms起步，巡航上限30，剩余1000 counts进入距离减速；S形限加速度60 counts/20 ms/s、限跃度300 counts/20 ms/s²。距离规划先降到6，再由编码器到达2100 counts触发全停，不使用固定3 cm补偿。
- 轮速执行继续使用逐轮正反向`kS+kV`＋`Kp=2、Ki=4`，混合测速阈值3 counts/最大100 ms窗口/200 ms无运动归零；航向保持、PWM240、600 ms堵转、按钮和板载IMU故障停车均保留。
- 换向时重新初始化四轮距离基准、PI、混合测速、S形状态和20 ms采样时间，避免Mode 42曾出现的820 ms首样本错误。
- Mode 45专项、独立工程全部历史主机回归和正式STM32主机回归通过；Keil ARM Compiler 5.06 update 5全量构建0 Error、0 Warning，Code 22576、RO-data 1592、RW-data 328、ZI-data 4056；HEX SHA-256为`AFB812D143ABDB7199F9108934684A4D34BE3F2424CF976EFB2606311ED43809`。实车尚未验证，第一步必须架空。

架空验证已经通过：5.140秒正常进入`state=3`，前进段到2104 counts、全停约800 ms、倒车段到2102 counts，`prof`由约6平滑升至30并在两段末端回到约6；倒车首两个100 ms窗口PWM仅53～59，没有换向首样本异常加力。全程最大PWM174，最终四轮PWM0，I2C/gap/UART/编码器非法跳变均为0。架空固定车架无法响应航向闭环，前进最终四轮绝对计数约2616/1607/2585/1610、倒车约1915/2305/1858/2331，左右差异不用于距离精度判定；当前进入落地验证。

当前地面首轮也安全通过：5.640秒正常`state=3`，前进/倒车进度2104/2102 counts；前进四轮绝对计数2111/2096/2117/2095、倒车2094/2108/2098/2110，段内最大差仅22/16 counts。相对航向全程0～0.376°，最大PWM160，诊断全为0。切零瞬间四轮混合速度约6～7 counts/20 ms，固件进入`state=3`后不再刷新编码器；用户实测最终多退约1 cm，主要记为6→0后的未记录滑行。相较Mode 44约3 cm已有改善，但单次结果不写补偿，先原样再重复两轮确认离散性。

三轮当前地面重复已经完成。第二轮5.660秒、两段2102/2104 counts，纵向约回原点；第三轮5.660秒、两段2102/2103 counts，前进/倒车四轮最大差27/22 counts、最大PWM170、最终相对航向+0.302°且诊断全0。三轮纵向实测范围约为多退1 cm至0 cm，不存在值得固化的固定偏置，因此冻结当前S形、1000 counts减速区和6档到点切零，不加制动提前量。第二、三轮均观察到起步极轻微右移，第三轮最终右后轮相对起点横向约在左侧2 cm；IMU航向≤0.404°且编码器前后平均几乎闭合，继续归为轮胎侧滑、四轮接地或摆放造成的横向平移，转入`B_eff`/滑移标定，不修改航向PID。

## 第三十轮：低速左圆弧`B_eff`标定`mode=46`

- 工程：`stm32_firmware/MDK-ARM/motor_beff_low_left_30deg.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_beff_low_left_30deg.hex`；RDK记录/计算脚本：`rdk/beff_calibration_monitor.py`。
- 动作是一个有界的前进左圆弧：基础轮速15 counts/20 ms，角速度差分上限9，因此左/右侧目标始终限制在不低于6、不高于24；相对航向目标`+30°`、容差`1°`、最大目标角速度`8°/s`，`phase=100`，正常完成`state=3`，12秒为故障硬限时。
- 保留逐轮正向`kS+kV`、固定`Kp=2/Ki=4`、混合测速、角度外环、角速度PI中环、PWM240、600 ms堵转、按钮和板载IMU故障停车。首轮不混入右转、中速或倒车，避免把方向和速度相关滑移平均掉。
- 离线按`left=(-d1-d3)/2`、`right=(d2+d4)/2`、`B_eff=((right-left)/7)/radians(arel/1000)`计算；IMU转角不足10°、未以Mode 46 `state=3`完成、阶段错误或任一诊断非零时拒绝输出标定值。
- Mode 46专项及独立工程全部历史主机回归、正式STM32主机回归均通过；Keil ARM Compiler 5.06 update 5全量构建0 Error、0 Warning，Code 21260、RO-data 1580、RW-data 340、ZI-data 4020，工程引用缺失0。HEX SHA-256为`FB08583A38464BA87D509752569581C942BE44D5A501E12676B9AE55DE53F25A`。
- Mode 46使用非阻塞蜂鸣提示：进入`state=2`短鸣200 ms，正常角度完成`state=3`鸣600 ms，人工停止或`state=5～11`故障鸣1200 ms。实车尚未验证。架空固定时车身不会产生30° IMU转角，可以等待12秒自动以`state=11`停车并鸣1200 ms；该结果只检查四轮均前进且右侧快于左侧、最终PWM0和诊断，不计算`B_eff`。架空通过后才允许落地自动完成并计算。

Mode 46低速左弧三次落地均正常完成，IMU终角29.021°/29.032°/29.017°，物理角约26.81°/25.88°/25.41°；`B_eff`分别416.6/352.7/396.0 mm，均值388.4 mm、中位数396.0 mm、样本标准差32.6 mm、范围353～417 mm。角度闭环重复性高，但前后轮滑移分配导致`B_eff`仍有约16.4%全范围，当前保留中位数和范围，不冻结绝对常数。

## 第三十一轮：低速右圆弧`B_eff`标定`mode=47`

- 工程：`stm32_firmware/MDK-ARM/motor_beff_low_right_30deg.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_beff_low_right_30deg.hex`。
- 与Mode 46保持同一基础15、差分上限9、角速度上限8°/s、30°幅值和全部安全保护，只把角度目标改为`-30°`并使用`mode=47、phase=101`；预期四轮均前进、左侧快于右侧，落地向右走弧线。
- `beff_calibration_monitor.py`新增`--expected-mode`和`--expected-phase`，右弧必须显式传入47/101；公式对负转角和负路程差仍输出正的`B_eff`，并增加反向单元测试。
- Mode 47专项、独立全部历史回归及正式STM32主机回归通过；Keil 0 Error、0 Warning，Code 21264、RO-data 1580、RW-data 340、ZI-data 4020，工程引用缺失0。HEX SHA-256为`6D81E1DF767D34F286FAA7C8EA2AE430361AC2A36121C63B1A4BAC71727EE468`；当前待首次架空12秒方向检查。

Mode 47右弧三次落地均正常完成，`B_eff=368.6/369.4/361.3 mm`，均值366.4 mm、中位数368.6 mm、样本标准差4.5 mm、范围361～369 mm；IMU终角幅值均值29.028°、极差0.040°。与左弧均值388.4 mm相差约22.0 mm（5.8%），当前低速方向基线保留左中位数396 mm/范围353～417 mm、右中位数369 mm/范围361～369 mm，不用单一绝对常数覆盖两侧。

## 第三十二轮：高速S形单向1 m停车`mode=48`

- 工程：`stm32_firmware/MDK-ARM/motor_high_speed_s_curve_stop_1m.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_high_speed_s_curve_stop_1m.hex`。
- 单向前进目标7000 counts（约1 m），巡航上限50 counts/20 ms；从可靠下限6经限加速度60、限跃度300的S形上升，剩余3000 counts（约42.9 cm）开始减速并最低保持6，到点统一停车。3000由Mode 45的1000按`(50/30)^2≈2.78`放大并取整，不是实测冻结值。
- `mode=48、phase=110`，15秒未到点为`state=11`；保留逐轮前馈、固定PI、混合测速、航向保持、PWM240、堵转/按钮/IMU故障停车，并使用开始200 ms、正常完成600 ms、异常1200 ms的非阻塞蜂鸣。
- Mode 48专项、独立全部历史回归及正式STM32主机回归通过；Keil 0 Error、0 Warning，Code 22140、RO-data 1588、RW-data 340、ZI-data 4060，引用缺失0。HEX SHA-256为`371E7651815B3D84EED33B894D22F4018755050C4A5EC212F20BB3C7647AD571`；当前待首次架空。

Mode 48架空已通过：4.720秒正常`state=3`，`dprog=7002`，`prof`从约6.16升至50并降到约6.16，最大PWM237、相对航向最大1.784°且诊断全0。固定架空时航向误差无法由轮地作用消除，末端负差速使左/右目标约7.32/5.00、速度约7～8/5～6，因此用户观察到左侧停得稍慢；四路PWM在完成时同时清零，不是左电机漏停。该空载差异不用于修改落地制动参数，当前进入落地1 m验证。

Mode 48落地第1次通过：4.940秒`state=3、dprog=7002`，物理前进99.3 cm（少0.7 cm）、后轮参考点向右1.1 cm。巡航四轮约50.8～51.3，剩余3000 counts后按计划减速，末端速度约5～6；最大PWM238且无240饱和，最大/最终航向约0.277°/0.274°，四轮累计最大差65 counts、诊断全0。架空左慢停未在落地重现，当前原参数重复2次，不加入补偿。

Mode 48三次落地物理距离99.3/98.8/99.2 cm，均值99.1 cm、样本标准差0.26 cm、极差0.5 cm；用时4940/4980/4980 ms，最大PWM238/231/237且无饱和，最终航向+0.274°/+0.200°/+0.299°，诊断全0。冻结当前目标50、3000 counts减速区和6档切零，不写+0.9 cm固定补偿；由平均7003.3 counts/991 mm反推当前表面直线有效比例约7.067 counts/mm，供长距离目标使用。

## 第三十三轮：3 m长距离无自适应基线`mode=49`

- 工程：`stm32_firmware/MDK-ARM/motor_long_straight_3m_baseline.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_long_straight_3m_baseline.hex`。
- 采用Mode 48已验证的目标50、S形加减速、剩余3000 counts减速和最低6；距离按三轮1 m有效比例取21200 counts（约3 m），`mode=49、phase=120`，20秒硬限时。
- 第一版明确不加入自适应PWM或学习差速，只延长恒速段，记录每1 m横向偏移、IMU航向、四轮轮速/PWM及最终距离，用于区分持续偏航、右轮速度不足和保持航向的平行侧移。
- 全部独立历史回归、正式STM32主机回归通过；Keil 0 Error、0 Warning，Code 22140、RO-data 1588、RW-data 340、ZI-data 4060，引用缺失0。HEX SHA-256为`C6A72C3C03842B0BBC1AEE50D8F1D6D6FDFCF291C6453CA9EDEB0BB136713C33`。

Mode 49尚未实车，按用户要求由4 m版本直接接替。

## 第三十四轮：4 m长距离无自适应基线`mode=50`

- 工程：`stm32_firmware/MDK-ARM/motor_long_straight_4m_baseline.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_long_straight_4m_baseline.hex`。
- 保持目标50、S形加减速、剩余3000 counts减速和最低6，距离按7.067 counts/mm取28270 counts（约4 m）；`mode=50、phase=130`，25秒硬限时。
- 第一版仍不含任何自适应或固定左右PWM偏置。地面需标记1/2/3/4 m横线，记录每米横移，建立学习算法之前的原始基线。
- 全部独立历史回归、正式STM32主机回归和Keil构建通过；0 Error、0 Warning，Code 22140、RO-data 1588、RW-data 340、ZI-data 4060，工程引用缺失0。HEX SHA-256为`3249FA645BDD1978BA4BA52521F1776E3D80AEADB60C2A2ED8ACF28ABC3A5ED1`。

Mode 50落地第1次13.480秒正常`state=3、dprog=28275`，物理前进400.5 cm；车头/车尾均向右18.9/17.6 cm，前后只差1.3 cm。IMU在约1/2/3/4 m处为+0.065°/-0.085°/+0.217°/+0.232°，全程最大0.314°、最终+0.249°；巡航四轮速度约50.26/50.00/50.41/50.14，最大PWM240仅1个样本且诊断全0。

第2次13.460秒同样正常`state=3、dprog=28275`，物理前进399.5 cm，车头/车尾向右17.0/15.8 cm，前后只差1.2 cm；相对航向全程约-0.317°～+0.253°、最终+0.242°，巡航四轮约50.14/49.98/50.31/50.02，最终左右编码器平均差170 counts，诊断全0。两次平均纵向400.0 cm，末端中心向右18.25/16.40 cm，仅相差1.85 cm，重复确认是保持航向的整体右移，不支持“右轮持续慢导致右偏航”；不得按时间盲加右轮PWM。当前原样完成第3次冻结基线。

第3次13.480秒正常`state=3、dprog=28274`，物理前进399.6 cm，车头/车尾向右13.2/12.5 cm，前后只差0.7 cm；相对航向-0.267°～+0.352°、最终+0.297°，巡航四轮约50.14/50.06/50.26/49.98，最终左右编码器平均差145 counts，编码器非法跳变、周期、UART诊断均为0。`i2c=1`从日志首帧起保持不变，表示启动进入待按键状态前发生过一次I2C事务失败并已按现有状态机恢复、重新校准；运行期间未新增且`imu=2`持续就绪，不能写作“全部诊断为0”，后续继续观察是否复现。

三次纵向均值399.87 cm、样本标准差0.55 cm、范围399.5～400.5 cm；末端中心均向右18.25/16.40/12.85 cm，均值15.83 cm、样本标准差2.74 cm，车头与车尾差仅1.3/1.2/0.7 cm。Mode 50无自适应基线冻结为“纵向重复性良好、航向稳定、存在方向一致但幅值变化的平行右移”。STM32编码器与IMU无法观测绝对横向位置，不加入固定时间/PWM补偿；下一步先用反向同轨测试区分车体与地面因素，再由RDK位置观测/NMPC处理横向误差。

反向同轨归因测试把整车旋转180°后仍以前进方式返回：13.500秒正常`state=3、dprog=28271`，物理前进400.2 cm，车头/车尾仍向车辆右侧15.6/14.4 cm，中心右移15.0 cm。相对航向-0.057°～+0.303°、最终+0.234°；巡航四轮约50.24/49.97/50.29/50.07，最终左右编码器平均差142.5 counts，全部诊断为0。车辆右侧在旋转180°后对应相反地面物理侧，因此排除“固定地面横坡是唯一主因”，侧滑主要随车体坐标变化。

## 第三十五轮：4 m左2°蟹行角补偿`mode=51`

- 四次4 m的车体右移中心为18.25/16.40/12.85/15.00 cm，对应速度方向相对车体约右偏2.61°/2.35°/1.84°/2.15°，合并均值约2.24°。首轮保守使用相对航向`+2.000°`（左偏）抵消右侧滑，不直接叠加固定右轮PWM。
- 保留Mode 50的目标28270 counts、速度50、S形加减速、3000 counts减速区、最低6和25秒硬限时；仅设置`mode=51、phase=140、atgt=2000`。角度外环达到2°后自动把目标角速度和左右差速收回，不会随时间继续累加。
- 工程：`stm32_firmware/MDK-ARM/motor_long_straight_4m_crab_left_2deg.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_long_straight_4m_crab_left_2deg.hex`。
- 专项测试覆盖正2°初始左转、到角后差速归零、超过目标后的反向修正、4 m减速完成和未到距离硬超时；全部独立历史回归及正式STM32主机测试通过。Keil 0 Error、0 Warning，Code 22148、RO-data 1588、RW-data 340、ZI-data 4060，工程60个引用缺失0。HEX SHA-256为`32DDE9256E58E8ECA8C05066FE7B588752D76D59459020A1BB550E036E7BBDC3`。
- 整车只有一个电源，烧录时保持整车通电；必须牢固架空四轮并且不得按PB3。首次架空只短按运行约3秒后用PB3人工停车，确认`mode=51、phase=140、atgt=2000`、`yrt`为正且左目标低于右目标、PWM受限。固定架空时车体不会真正转动，IMU航向不可能自行到+2°，不得据此误判闭环；到角保持与4 m停车必须在架空方向检查通过后落地验证。

首次架空日志只记录到运行7.337秒，文件在`state=2、dprog=17472`时结束，没有包含停车状态。起步`arel=0.007°、yrt=+3.986°/s、tl/tr=5.00/7.24`，补偿方向正确；4.537秒到`arel=1.988°`时`yrt=0、ydiff=0、tl=tr=50.00`，证明到角后没有继续累加差速。车体随后因架空支撑允许小幅转动而过冲，5.037秒从`arel=2.254°`开始给负角速度反向修正；记录末尾`arel=3.274°、yrt=-2.548°/s`，PWM峰值239且全部诊断为0。控制方向、到角归零、过角反向和限幅通过，但必须补读当前`state=3/4`或重取完整停车日志后，才能判定本轮架空完整通过。

补查时固件处于`state=1`，随后用户再次按PB3启动并在1.330秒、`dprog=2366`时人工停车；状态稳定进入`state=4`，四路PWM全部为0，运行PWM峰值171/237/169/236且全部诊断为0。虽然该日志不是纯静态补读，但它补齐了PB3安全停车证据。结合首份日志，Mode 51架空的补偿方向、到角归零、过角反向、PWM限幅和人工停车全部通过，可以进入首次落地4 m验证；自动定距离停车由相同Mode 50路径的三次实车及Mode 51专项主机测试覆盖，仍需在Mode 51落地日志中再次确认。

Mode 51首次落地13.360秒正常`state=3、dprog=28270`，物理前进约400 cm；用户以起点左前/左后轮同时贴线为0基准，终点左前/左后轮均向右9.6/9.1 cm，前后只差0.5 cm，并观察约236 cm后才开始出现明显右移。相对航向全程0.033°～2.363°、最终2.264°；约1/2/2.36/3/4 m处为2.209°/2.001°/2.093°/2.189°/2.247°，对应时刻`yrt=0、ydiff=0、tl=tr`，证明后段右移不是航向环脱离2°目标，而是实际侧滑仍超过固定2°补偿。巡航四轮约50.52/50.37/50.53/50.29，PWM240仅M1/M3各1个样本，最终左右编码器平均差50.5 counts且全部诊断为0。当前保持Mode 51原样再重复2次，记录开始偏移距离及终点左前/左后轮偏移；重复后再决定固定增角还是按距离缓慢调度蟹行角。

Mode 51第2次物理前进401 cm，用户观察约158 cm开始明显偏移，终点左前/左后轮向右12.1/11.0 cm；对应日志尚未复制到仓库，因此航向、自动停车和诊断仍待核验。偏移开始点与第1次相差78 cm，已经说明不能冻结固定距离调度。用户随后决定暂停无标识物横向定位方案，先直接试验4°补偿边界。

## 第三十六轮：4 m左4°蟹行角边界试验`mode=52`

- 独立保留Mode 51，新建`mode=52、phase=150、atgt=4000`；其余目标28270 counts、速度50、S形加减速、3000 counts减速区、最低6、25秒硬限时和全部安全保护不变。
- 4°高于四次基线估计约1.84°～2.61°的侧滑范围，仅用于判断是否从右偏跨到左偏，不能作为最终比赛参数。角速度仍由角度Kp2.0和最大8°/s限制，左右速度差仍受15 counts及低速余量限制。
- 工程：`stm32_firmware/MDK-ARM/motor_long_straight_4m_crab_left_4deg.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_long_straight_4m_crab_left_4deg.hex`。
- 4°专项、全部独立历史回归和正式STM32主机测试通过；Keil 0 Error、0 Warning，Code 22148、RO-data 1588、RW-data 340、ZI-data 4060，工程60个引用缺失0。HEX SHA-256为`100F6E148E14D5BF16E0E70C1338D573F42D3C17231B7D078F5976D7F34EF00C`。
- 首次必须牢固架空短测约3秒并用PB3停车，只验证`mode=52、phase=150、atgt=4000`、初始正`yrt`、左目标低于右目标、PWM限幅和人工停车；通过后才允许落地4 m。

用户决定跳过Mode 52架空并直接落地。首次落地13.420秒正常`state=3、dprog=28273`；以左前/左后轮起点贴线为0，终点分别向左3.1/3.6 cm，中心左移3.35 cm、前后只差0.5 cm，确认4°轻微过补偿。相对航向0～4.361°、最终4.222°；约0.5/1/2/3/4 m为4.354°/4.226°/4.238°/4.266°/4.212°，表明4°在约0.5 m前已经建立并全程保持。巡航四轮约50.45/50.19/50.53/50.43，PWM240仅M2两个、M4一个样本，最终左右编码器平均差-23 counts且全部诊断为0。2°两次终点中心向右9.35/11.55 cm、均值10.45 cm，4°中心向左3.35 cm；按残差线性插值的零点约3.51°，下一候选取3.5°。纵向已由Mode 48/50/51/52重复验证，后续可不再每轮人工量前进距离，但必须继续确认日志自动`state=3、dprog≈28270`并测横向偏移。

## 第三十七轮：4 m左3.5°蟹行角插值验证`mode=53`

- 根据2°平均右残差10.45 cm和4°左残差3.35 cm的线性零点3.51°，设置`mode=53、phase=160、atgt=3500`；独立保留Mode 51/52，其余距离、速度、S形、控制器、限幅和保护完全不变。
- 工程：`stm32_firmware/MDK-ARM/motor_long_straight_4m_crab_left_35deg.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_long_straight_4m_crab_left_35deg.hex`。
- 3.5°专项、全部独立历史回归和正式STM32主机测试通过；Keil 0 Error、0 Warning，Code 22148、RO-data 1588、RW-data 340、ZI-data 4060，工程60个引用缺失0。HEX SHA-256为`DFC9B584F38CC365AA09352C6F5DFD45F4083E41E8FC8C24F894E5CBFEE35DCE`。
- 用户已直接落地验证同控制结构的2°和4°版本，本轮按其测试选择允许直接落地；仍须确认`mode=53、atgt=3500`，左右30 cm安全边界、PB3随时停车和最终日志自动`state=3`。

## 首轮参数

- 控制周期：20 ms。
- 四轮统一目标：30计数/20 ms，遥测中为`target=3000`。
- 前馈PWM：130；硬上限240/1049（约22.9%）。
- `Kp=2.00, Ki=0, Kd=0`。首轮只验证P环，未开始积分和微分整定。
- 运行时间：10秒。
- 依据2026-08-18 PWM160实测，目标低于前一轮架空速度。

## 第二轮PI参数

- 保持`Kp=2.00`和`Kd=0`，只增加`Ki=0.50`。
- 积分仍限制在`-100～+100`，PID修正限制在`-80～+80`，最终PWM仍不超过240。
- 两个Keil工程共用同一套硬件和安全代码：`motor_four_speed_pid_imu.uvprojx`生成首轮P环HEX，`motor_four_speed_pi_imu.uvprojx`生成第二轮PI HEX。
- 选择0.50是因为首轮P环稳定但存在约1%～4%稳态误差；该值在持续1计数误差5秒时只增加约2.5 PWM。

## 第三轮3秒落地直行观察

- 使用已经通过架空测试的`Kp=2.00, Ki=0.50, Kd=0`，目标仍为30计数/20 ms。
- 只把硬运行时间缩短为3000 ms，遥测增加`mode=1`作为落地观察版本标识；不使用IMU修正电机。
- 按理论1061.268计数/输出轴圈和48 mm轮径估算，理想直行距离约0.64 m，仅用于准备测试场地，不作为实际里程标定。
- 必须在至少2 m长、1 m宽的平整空旷区域测试，操作人员跟随并随时按PB4/PB5或断开12 V；禁止在桌面、高台、坡面或人员脚边运行。

## 第四轮Ki=1.0落地复测

- 第三轮实测基本直线且左右累计差仅0.33%，但最后1秒速度仍比目标低约10%。
- 第四轮只把`Ki`从0.50提高到1.00，遥测标识为`mode=2,ki=100`；`Kp=2.00`、`Kd=0`、目标30计数/20 ms、3000 ms硬限时和所有安全限幅均不改变。
- 仍在同一平整地面、同一电池状态和同一直线方向测试，便于和57.5 cm基线直接比较。

## 第五轮Ki=2.0落地复测

- Ki=1.0仍稳定，但最后1秒速度误差约8.0%～8.7%，PWM仅141～147。
- 第五轮只把`Ki`提高到2.00，遥测标识为`mode=3,ki=200`；其余目标、Kp、Kd、硬限时和安全限幅完全不变。
- 继续使用相同场地、方向和测距方式；如果出现明显蛇形、速度越过目标后持续上升或机械偏移明显增大，立即停止并退回Ki=1.0。

## 第六轮Ki=4.0冻结候选

- Ki=2.0末段误差已经降至约4.0%～5.3%，仍无过调；最后验证一档`Ki=4.00`。
- 遥测标识为`mode=4,ki=400`，其余目标、Kp、Kd、3000 ms硬限时、积分/修正/PWM限幅全部不变。
- 若末段均值达到目标约±3%且无持续过调、蛇形或明显偏移，则冻结该内层轮速PI，不再继续提高Ki。

## 第七轮左弧线航向辨识

- 内层轮速PI已经冻结为`Kp=2.00, Ki=4.00, Kd=0`，本轮不再调整轮速参数。
- 左侧M1/M3目标为25计数/20 ms，右侧M2/M4目标为35计数/20 ms，硬运行时间3000 ms；遥测标识为`mode=10,tl=2500,tr=3500`。
- 本轮只辨识左右轮速差到板载IMU角速度及航向变化的关系，IMU不参与电机闭环修正，因此还不是角速度PID。
- 从车顶向下看，正常应向左走弧线并逆时针转动，板载航向应增加。若方向相反、原地急转或明显失控，立即按PB4/PB5并断开12 V。
- 测试必须放在至少2 m × 2 m的平整空旷地面，车头前方及左侧不得有人或障碍物。

## 第八轮增强左弧线航向辨识

- 第七轮`25/35`目标在地面上实际只形成约2.5计数/20 ms的左右轮速差，板载IMU净航向约增加8.74°，不足以可靠拟合角速度增益。
- 第八轮只将左侧M1/M3目标改为20、右侧M2/M4目标改为40计数/20 ms，遥测标识为`mode=11,tl=2000,tr=4000`；轮速PI、安全限幅和3000 ms硬停车保持不变。
- 右侧目标可能因PWM及轮胎滑移限制而无法达到40，本轮关注实际轮速差和IMU响应，不以达到目标值作为通过条件。
- 预期仍是从车顶看向左走弧线并逆时针转动，但角度会明显大于第七轮；必须使用至少2 m × 2 m空地，并准备随时按PB4/PB5及断开12 V。

## 第九轮板载IMU角速度P环

- 两个开环辨识点的实际轮速差约2.5/3.65计数每20 ms，对应IMU平均角速度约2.8/4.6°/s，方向和增益单调一致，可以开始保守的中间层角速度闭环。
- 目标角速度为逆时针`+4.0°/s`；差速前馈为8计数/20 ms，角速度P为1.0计数/(°/s)，差速硬限幅0～10，角速度输入另加alpha=0.2低通。首轮Ki/Kd均为0。
- 每个20 ms周期计算动态目标：左侧=`30-差速`，右侧=`30+差速`；因此目标始终限制在左20～30、右30～40，不允许本轮控制器反向转向。
- 遥测标识为`mode=12,yrt=4000`；`yrctl`为控制器低通角速度，`ydiff`为当前差速的100倍，`tl/tr`为动态左右轮速目标的100倍。
- 本轮仍只运行3000 ms。正常应从车顶看稳定向左转，角速度稳定后`yrctl`应接近4000，`ydiff`应从1000回落到约800附近；实车结果决定是否增加角速度Ki。

## 第十轮角速度P环前馈修正

- 第九轮最后1秒`yrctl`约5.00°/s，高于4.00°/s目标约25%，而`ydiff`已回落到约6.99，确认反馈方向正确、前馈8偏大。
- 第十轮只把差速前馈从8降为6；目标4.0°/s、Kp=1.0计数/(°/s)、Ki/Kd=0、差速0～10限幅、alpha=0.2低通、内层轮速PI和3000 ms停车均不变。
- 遥测标识为`mode=13,yrt=4000`。启动时误差约4°/s，因此`ydiff`仍应先到1000；接近目标后应回落到约600，动态目标约`tl=2400,tr=3600`。

## 第十一轮角速度PI

- 第十轮前馈6的最后1秒`yrctl`仍约4.91°/s，`ydiff`约5.09，继续单独降低前馈的效果有限。
- 第十一轮保留目标4.0°/s、前馈6和Kp=1.0，只增加Ki=0.5计数/(°/s·s)，积分限制在±4°·s并使用条件积分抗饱和；差速仍限制0～10。
- 遥测标识为`mode=14,yki=50`；`yint`为角速度误差积分的100倍。当前偏快时`yint`应逐渐变为负值，并进一步降低`ydiff`。
- 仍只运行3000 ms。最后1秒`yrctl`进入3600～4400 mdps、无持续振荡且`ydiff`不长期打边界，才冻结中间角速度环。

## 第十二轮带积分分离的角速度PI

- 第十一轮启动阶段先积累正积分，导致3秒内末段仍偏快；第十二轮增加积分分离，只在`|目标角速度-低通角速度|≤1.0°/s`时更新积分。
- 目标4.0°/s、前馈6、Kp=1.0、Ki=0.5、Kd=0、积分限幅±4、差速限幅0～10和内层轮速PI均不变；遥测标识`mode=15,yki=50`。
- 启动大误差阶段`yint`应保持0；进入3～5°/s范围后才积分。若随后持续偏快，`yint`应成为负值并降低`ydiff`。

## 第十三轮高激励角速度PI

- 用户要求加快调试并提高实用转向速度，因此跳过第十二轮4°/s实车测试，直接测试8°/s高激励版本。
- 参数为目标8°/s、前馈12、Kp=2.0、Ki=1.0、Kd=0、积分限幅±3、积分分离区±2°/s、差速限幅0～15；动态轮速目标始终限制在左15～30、右30～45计数每20 ms。
- 遥测标识`mode=16,yrt=8000,ykp=200,yki=100`，仍保持3000 ms硬停车、PWM上限240和全部按钮/堵转/IMU保护。
- 预计3秒净转角约20～30°。若`ydiff`持续1500且`yrctl`仍明显低于8000，说明当前轮速/PWM执行能力达到上限，下一步直接处理执行器饱和，不再小步调参。

## 第十四轮高权限角速度PI

- 第十三轮`ydiff`几乎全程1500且右侧PWM固定210，确认轮速修正±80限制了外侧轮加速。
- 第十四轮只把本测试的轮速修正限幅扩大为±110，使右侧PWM最高可从210增加到240；目标8°/s、角速度PI、动态轮速目标、差速15和3秒停车均不变。
- 遥测标识`mode=17`。这是提高已有PWM范围内的控制权限，不提高PWM240硬上限；首次运行需重点观察是否明显急转或打滑。

## 安全状态

- 0等待板载IMU，1等待PB3，2运行，3完成，4按钮中止。
- 5～8分别为M1～M4堵转，9为IMU故障，10为初始化故障。
- PB3在运行中为停止按钮；PB4/PB5任何时候均停止。
- 任一轮600 ms反馈不足、IMU离开READY或到达10秒，四轮PWM和方向全部清零。

## 完整指令

Windows PowerShell，仓库根目录：

```powershell
& ".\tests\motor_four_speed_pid_imu\tests\run_host_test.ps1"

scp -O `
  ".\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_four_speed_pi_imu.hex" `
  ".\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" `
  sunrise@192.168.1.204:/home/sunrise/
```

RDK，保持12V电机动力断开后烧录：

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/motor_four_speed_pi_imu.hex verify reset exit"
```

启动记录：

```bash
sudo python3 /home/sunrise/speed_pid_monitor.py \
  --port /dev/ttyS1 \
  --baud 115200 \
  --seconds 30 \
  --output /home/sunrise/speed_pi_imu.log
```

看到`state=1,imu=2,ki=50`后确认四轮完全架空，接通12V并短按PB3。正常应运行10秒并进入`state=3,elapsed=10000`。`s1～s4`目标为3000，`p1～p4`必须不超过240。若仍显示`ki=0`，说明烧录的还是首轮P环HEX，禁止继续本轮测试。

取回日志：

```powershell
scp -O sunrise@192.168.1.204:/home/sunrise/speed_pi_imu.log `
  ".\tests\motor_four_speed_pid_imu\speed_pi_imu.log"
```

异常时按PB4/PB5并立即断开12V；串口STOP和固件保护不能替代物理断电。

## 构建结果

## 第二十二轮：标称 1.00 m 定距离减速停车

本轮是独立实车标定固件，不写入正式比赛动作接口。启动后以四轮前进方向编码器增量绝对值的平均数作为距离进度，目标为`6800 counts`。该值根据既有定时直线数据估算为约`1.00 m`，并非已经冻结的机械标定值。

- `mode=30`，板载LSM6DS3TR-C必须为`imu=2`后才允许启动。
- 前400 ms由10线性升至30计数/20 ms；剩余1800计数开始线性减速，最低10计数/20 ms。
- 航向目标锁定为启动时的相对0°，沿用已验证的航向角P外环、角速度PI中环和四轮速度PI内环。
- 达到6800平均计数立即进入`state=3`并清零四轮PWM；10秒仍未达到则进入`state=11`超时故障并停车。
- 任一轮堵转、板载IMU异常或按钮停止仍立即清零四轮输出。实车首跑必须量取同一车体参考点的实际位移，用`新计数=6800×100/实测厘米`修正下一版。

专用工程：`stm32_firmware/MDK-ARM/motor_distance_stop_1m.uvprojx`。

专用HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_distance_stop_1m.hex`。

构建结果：Keil ARM Compiler 5.06 update 5，0 Error、0 Warning；Code 20796、RO-data 1468、RW-data 320、ZI-data 3848；SHA-256为`289E3C9C947DDC9EDBE84B326A9084B51DF911118F999E4FC67B6D5234910848`。主机测试覆盖距离曲线、到达停车、超时故障、航向修正、堵转、按钮和IMU故障，均已通过；实车距离待测。

Windows上传命令：

```powershell
scp -O `
  ".\tests\motor_four_speed_pid_imu\stm32_firmware\MDK-ARM\stm32_firmware\motor_distance_stop_1m.hex" `
  ".\tests\motor_four_speed_pid_imu\rdk\speed_pid_monitor.py" `
  sunrise@192.168.1.204:/home/sunrise/
```

RDK烧录命令（烧录时断开12 V电机动力）：

```bash
sudo openocd \
  -f interface/stlink.cfg \
  -f target/stm32f4x.cfg \
  -c "adapter speed 1000" \
  -c "program /home/sunrise/motor_distance_stop_1m.hex verify reset exit"
```

RDK记录命令：

```bash
sudo python3 /home/sunrise/speed_pid_monitor.py \
  --port /dev/ttyS1 \
  --baud 115200 \
  --seconds 20 \
  --output /home/sunrise/distance_stop_1m.log
```

看到`mode=30,state=1,imu=2,dtgt=6800`后，将车放在至少1.5 m无障碍直线路面，用车头固定参考点对齐0 cm，接通12 V并短按PB3。正常应在约1 m处自动停车并出现`state=3`。若出现`state=5～11`、明显偏航、异常声响或车轮不转，立即按PB4/PB5并切断12 V，不得重复启动。

Windows取回日志：

```powershell
scp -O sunrise@192.168.1.204:/home/sunrise/distance_stop_1m.log `
  ".\tests\motor_four_speed_pid_imu\distance_stop_1m.log"
```

记录实际纵向距离、左右偏移，并说明测量所用的车体参考点。串口监视可以在记录结束后按`Ctrl+C`退出，但`Ctrl+C`或`exit`不是电机急停。

### 第二十二轮第二版距离校准

首版实车在`dprog=6809`时正常进入`state=3`，实际纵向距离为96.8 cm；四轮最终绝对计数为`6844/6784/6816/6792`，最大差0.88%，相对航向`+0.270°`，I2C、采样间隙、UART和编码器非法跳变均为0。按`6809/96.8×100=7034.09`计算，第二版目标取`7034 counts`，遥测改为`mode=31`；速度、1800计数减速区及全部三环和安全参数不变。

第二版工程：`stm32_firmware/MDK-ARM/motor_distance_stop_1m_v2.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_distance_stop_1m_v2.hex`。Keil全量构建0 Error、0 Warning，SHA-256为`5908E4EEBE260A5DF678739DD35D5859B802DE3B8EC79652859786F3E12323CD`；1 m复测待完成。

第二版实车在`dprog=7043,state=3`时停车，实际纵向距离101 cm、右偏2.6 cm；最终四轮绝对计数`7067/7024/7064/7018`、最大差0.70%，相对航向`+0.250°`，全部故障字段为0。两次实测分别折算为7034和6973 counts/m，因此第三版取中间且便于维护的`7000 counts/m`，遥测`mode=32`。第三版只修改距离目标，需在同一场地连续测3次，以平均距离和极差判断是否能够冻结。

第三版工程：`stm32_firmware/MDK-ARM/motor_distance_stop_1m_7000.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_distance_stop_1m_7000.hex`。Keil全量构建0 Error、0 Warning，SHA-256为`419374A2922F9A8F920765B3C9F7709D8E67872CF0D71B2F3E190635ADE45880`。

第三版同场地连续三次实测为100.8、100.5、100.6 cm，平均100.63 cm、极差0.30 cm，相对1 m平均误差+0.63%；三次均在5260 ms以`state=3`正常停车，最终平均进度为7003/7013/7013。最终相对航向为`+0.222°/+0.146°/+0.323°`，四轮计数最大差均小于1%，IMU/I2C/UART/编码器诊断全部正常。因此冻结`7000 counts/m`，即`7 counts/mm`，不再为消除约6 mm系统误差继续牺牲整数换算和重复性。三次右偏2.0/3.3/2.9 cm，平均2.73 cm；该横偏与很小的IMU航向变化不一致，不修改已冻结的航向PID，后续由摆放、地面条件和视觉位置层处理。

随后使用前后两个车身中心点同时对齐1 m地面基准线复核：停车后车头和车尾均右偏3.2 cm，车身仍与基准线平行，前进100.8 cm。日志在5260 ms以`state=3,dprog=7010`正常停车，运行全过程相对航向仅在`-0.256°～+0.332°`之间、最终`+0.241°`，全部诊断为0。该航向幅度不足以造成3.2 cm横移，而且车头车尾等量偏移不符合持续右转，因此基本排除短时IMU漂移是主要原因；当前现象记录为轮胎侧滑、轮轴/轮面几何或场地造成的约1.8°速度方向侧偏。不得为补偿横向位置误差给航向PID加入固定偏置。

## 第二十三轮：后退 50 cm 定距离测试

本轮首次验证四轮闭环倒车，使用独立测试固件`mode=33`。四轮逐轮翻转方向电平，倒车编码器原始符号应为M1/M2/M3/M4=`+/-/+/-`。由于倒车时相同车体角速度所需的轮速幅值差与前进相反，航向保持差速已专门反向，禁止直接复用前进差速符号。

- 目标`3500 counts`，按冻结的`7000 counts/m`对应标称50 cm。
- 前400 ms由8升至25计数/20 ms；剩余1200计数开始线性减速至8。
- 板载LSM6DS3TR-C保持启动航向；达到目标进入`state=3`，8秒未达到进入`state=11`。
- PB3运行中停止、PB4/PB5急停、IMU故障和任一轮600 ms堵转保护保持有效。
- 首轮地面测试必须确保车尾后方至少80 cm无障碍，并有人守住物理总电源。

工程：`stm32_firmware/MDK-ARM/motor_reverse_distance_50cm.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_reverse_distance_50cm.hex`。方向电平、反向编码器符号、倒车航向差速、距离完成、超时、堵转和IMU故障主机测试通过；Keil全量构建0 Error、0 Warning，Code 20796、RO-data 1468、RW-data 320、ZI-data 3848，SHA-256为`820AF0BE65569078C87EF77D8C2AD350961F0FC4572108288BCE3A1D20FAE770`。实车待验证。

实车后退50.4 cm且基本无横向偏移，在3120 ms以`state=3,dprog=3512`正常停车；原始四轮增量`3489/-3529/3495/-3536`符合`+/-/+/-`倒车符号，四轮绝对计数最大差1.34%，最终相对航向`+0.308°`。IMU、I2C、采样间隙、UART和编码器非法跳变均为0。本项通过，冻结当前倒车方向、编码器符号、航向差速和50 cm距离曲线。

## 第二十四轮：前进 50 cm—全停—后退 50 cm

本轮`mode=34`验证运行中的安全方向切换，动作固定为：前进3500计数、四路PWM和八个方向脚全部清零800 ms、后退3500计数、最终停车。换向后重新建立四轮编码器起点和板载IMU相对0°，并重置轮速PI、角速度PI、距离曲线和堵转窗口，严禁带PWM或残留积分直接反转。

- `phase=1`前进，`phase=2`全停800 ms，`phase=3`后退。
- 前后两段均以8～25计数/20 ms运行，前400 ms加速、剩余1200计数减速。
- 总过程15秒硬超时；任意阶段PB3/PB4/PB5、IMU故障或驱动轮堵转都会统一停车。
- 实车应前进约50 cm后明显静止0.8秒，再退回起点；测量最终车身参考点距离起点的纵向和横向误差。

工程：`stm32_firmware/MDK-ARM/motor_forward_reverse_50cm.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_forward_reverse_50cm.hex`。主机测试验证了前进完成、停机阶段PWM/方向脚全零、800 ms下限、反向电平、倒车航向差速、重新计距及最终停车；全部历史回归通过。Keil全量构建0 Error、0 Warning，Code 21360、RO-data 1472、RW-data 328、ZI-data 3848，SHA-256为`EBF64ABE96997A6579266BC55872B0C5E9842B5FB2CFB66E1289367D8209D35E`。实车待验证。

实车前进约50.6 cm，停顿明显，后退后基本回到起点。日志阶段顺序严格为`1→2→3`；`phase=2`记录到连续8个100 ms窗口且四路PWM始终为0，满足800 ms换向死区。全程6980 ms后以`state=3,phase=3,dprog=3500`正常停车，反向段四轮增量`3489/-3507/3483/-3523`、最大差1.14%，最终相对航向`+0.343°`，全部诊断为0。本项通过，冻结前进—停机—后退安全换向流程。

## 第二十五轮：L形路径并倒回转弯点

本轮`mode=35`按七阶段运行：前进30 cm、全停800 ms、单侧驱动左转90°、全停800 ms、沿新方向前进30 cm、全停800 ms、沿新方向后退30 cm并最终停车。`phase=1～7`与上述阶段一一对应。

- 两段前进和最后倒车目标均为2100计数，按`7000 counts/m`对应30 cm；速度8～25计数/20 ms，剩余800计数减速。
- 左转阶段左侧M1/M3方向脚和PWM保持0，仅右侧M2/M4前进；使用已通过双向360°测试的单侧驱动安全参数，目标90°、达到88°阈值即停止。
- 每次动作切换都先保持四路PWM和八个方向脚全零800 ms，再重置对应PI、编码器/航向基准及堵转窗口。
- 25秒总硬超时；按钮、板载IMU异常和活动驱动轮堵转在任意阶段都会统一停车。
- 最终位置应回到左转完成位置附近，而不是原始起点；车身应保持约左转90°的朝向。

工程：`stm32_firmware/MDK-ARM/motor_l_path_30cm_90deg_return.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_l_path_30cm_90deg_return.hex`。七阶段顺序、三次800 ms停机、左侧主动停轮、90°完成、转后直行、最后倒车、方向脚和故障停车主机测试及历史回归全部通过。Keil全量构建0 Error、0 Warning，Code 22464、RO-data 1472、RW-data 328、ZI-data 3848，SHA-256为`27AF6318CD8E831EDEAFED318FA653F0D6BBDBA96B5745FAE520AFFE4D76AB14`；实车待验证。

`rdk/speed_pid_monitor.py`新增`--display-every N`：日志仍保存全部100 ms遥测，终端仅每N条显示一次，`state`或`phase`变化仍立即显示。实车本轮使用`--display-every 5`，终端约2行/秒。

### 第二十五轮修正版：最终返回原始起点

用户要求最终能够直接测量相对原始起点的闭合误差，因此未实车的`mode=35`停止使用，修正版`mode=36`扩展为11阶段：前进30 cm、停、左转90°、停、前进30 cm、停、倒退30 cm、停、右转90°、停、再倒退30 cm。最终位置和朝向都应回到原始起始状态附近；`phase=1～11`与动作顺序一一对应，所有停机间隔均为800 ms。

右转阶段改为右侧M2/M4主动停轮、左侧M1/M3驱动，目标相对航向-90°；完成后重新建立最后倒车的航向和编码器基准。完整11阶段、左右单侧驱动、四次停机、三段直线、两次90°完成和最终停车主机测试通过。工程：`stm32_firmware/MDK-ARM/motor_l_path_return_start.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_l_path_return_start.hex`。Keil全量构建0 Error、0 Warning，Code 23084、RO-data 1472、RW-data 328、ZI-data 3848，SHA-256为`C5FEAFFCBA155E4FA08BC49F4CA99E101BDFC64C9AF22905DA9D60B968987A0F`；实车待验证。

`mode=36`首次实车在`phase=3`左转阶段停在`arel=87.558°`，旧阈值要求至少达到87.999°，因此尚未进入下一停机阶段；随后右侧活动轮M2连续600 ms无编码器变化，按设计触发`state=6`堵转保护并统一停车。此次现象不是90°后流程缺失，而是转向末端低目标速度不足以克服静摩擦，堵转保护正确生效。不得通过延长堵转时间或删除保护绕过。

修正版`mode=37`只把本组合路径的左右90°完成容差由±2°改为±3°，即达到±87°后立即进入800 ms全停阶段，避免在转向末端继续低扭矩顶住；轮速、角速度、PWM上限、600 ms堵转判据和全部故障停车逻辑不变。工程：`stm32_firmware/MDK-ARM/motor_l_path_return_start_fixed.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_l_path_return_start_fixed.hex`。全部隔离主机回归通过；Keil全量构建0 Error、0 Warning，Code 23084、RO-data 1472、RW-data 328、ZI-data 3848，SHA-256为`F340AF7C9E77F37A8B1A44F4FB718EF3392D521A0EBFBEFEF385D91571CDC1B3`；实车待验证。

`mode=37`实车完成全部11阶段并在`elapsed=20480 ms,state=3,phase=11`正常停车；第二次转向达到`arel=-87.014°`，最终直线段相对航向`+0.289°`，全部I2C、采样、UART及编码器诊断为0。但用户观察到第二次转向向前绕行。检查确认旧动作使用“右侧停、左侧向前”，只能恢复朝向，不能逆向复现第一次“左侧停、右侧向前”的转弯轨迹，因此`mode=37`路径几何不符合返回原点要求，停止使用。

`mode=38`把第二次转向改为第一次转向的严格逆动作：左侧M1/M3仍停轮作为同一支点，右侧M2/M4由第一次的向前改为反转；目标航向仍为-90°且达到-87°即停。这样第二次转向才沿同一圆弧退回，而不是绕另一侧向前画弧。方向脚、右侧反向编码器符号、活动轮堵转、转角完成及最终倒车主机测试和全部历史回归通过。工程：`stm32_firmware/MDK-ARM/motor_l_path_exact_return.uvprojx`；HEX：`stm32_firmware/MDK-ARM/stm32_firmware/motor_l_path_exact_return.hex`。Keil全量构建0 Error、0 Warning，Code 23064、RO-data 1472、RW-data 328、ZI-data 3848，SHA-256为`75BECD474E9D5E8BD70EC9A89CF4AFE52E6E58AFB7210F258ADF9E1F407EC375`；待实车复测最终闭合误差。

`mode=38`首次实车完整运行，在`elapsed=17380 ms,state=3,phase=11`正常停车；三段直线最终进度分别约2116、2107、2104/2110 counts，最后一段四轮为`2107/-2114/2108/-2114`，不是距离控制提前结束。两次转角约`+87.124°/-87.084°`，最终直线段相对航向`+0.232°`，所有诊断为0。实测首段31.1 cm，用户记录左转及左转后前进的组合尺寸45.5 cm；最终左偏8 cm，沿返回方向距起点仍差23.2 cm。

空间闭合误差来自单侧转向时零PWM轮并未机械锁止：第一次转向结束时左侧M1/M3仍被拖动约294/2233 counts，右侧M2/M4约4686/5085 counts；逆向转回时左侧仅约4/14 counts，右侧反向约3159/2580 counts。两次IMU转角虽相等，但四轮实际轨迹不互为逆过程，因此仅凭航向角和分段编码器距离无法保证二维位置闭合。不得直接把23.2 cm永久加到最后倒车距离；先重复同一测试判断该滑移误差是否稳定，比赛闭环最终仍需视觉/位置反馈。

第二次原样复测同样正常在`elapsed=18640 ms,state=3,phase=11`完成；最后一段`dprog=2115`、四轮`2115/-2117/2107/-2123`，两次转角约`+87.015°/-87.093°`，最终相对航向`+0.276°`且全部诊断为0。实测首段约29 cm，左转后前轮距起点线垂直距离约18 cm，连同随后前进的组合尺寸仍约45.5 cm；最终距起点约8 cm、右偏6.1 cm。

两轮空间误差不但幅值不同，横向方向也从左偏8 cm翻转为右偏6.1 cm。第二轮第一次转向的左侧M1/M3被动量约7/2087 counts，逆转时却约1533/68 counts；这与首轮294/2233及4/14 counts明显不同，再次确认车体每次绕不同轮胎接地点转动。该误差不满足固定补偿条件，停止继续重复或增加最终倒车距离。控制板使用TB6612，但仓库尚无已按实物核验的制动真值表；保持当前全低安全停车，不擅自切换主动制动电平。下一步先检查四轮静载接地、轮轴平行度、轮胎松紧/摩擦和左右前后载荷，再由视觉位置层完成二维闭合。

- Keil ARM Compiler 5.06 update 5：0 Error、0 Warning。
- Code 18968、RO-data 1324、RW-data 248、ZI-data 3568。
- HEX SHA-256：`8733E8C44E4AD4A7A602A1F4E0FA155679ED75DAC20D59B8986A9BB3F7FF6F55`。
- 第二轮PI工程Keil全量构建：0 Error、0 Warning；Code 18972、RO-data 1324、RW-data 248、ZI-data 3568。
- 第二轮PI HEX SHA-256：`0B582C8A4DD37781CD93812ECF2A4A29F75B84F9C70EE0D4530F618193C3722F`。
- 第三轮3秒落地观察工程Keil全量构建：0 Error、0 Warning；Code 18956、RO-data 1332、RW-data 248、ZI-data 3568。
- 第三轮HEX SHA-256：`B22D2D0312D0940DF4E232853E9B698788397DFE3D12F4EE1A121CD12516B015`。
- 第四轮Ki=1.0落地复测工程Keil全量构建：0 Error、0 Warning；Code 18972、RO-data 1332、RW-data 248、ZI-data 3568。
- 第四轮HEX SHA-256：`90A5C1555494AD6790FABE7C22B5CD37241D338DB7FAAA59C4B9051B4024D551`。
- 第五轮Ki=2.0落地复测工程Keil全量构建：0 Error、0 Warning；Code 18972、RO-data 1332、RW-data 248、ZI-data 3568。
- 第五轮HEX SHA-256：`A1FFA66D3B6A02DF678304E0C2BDF203375E82A4F68929E6B2C8B5F46138D52D`。
- 第六轮Ki=4.0冻结候选工程Keil全量构建：0 Error、0 Warning；Code 18976、RO-data 1332、RW-data 248、ZI-data 3568。
- 第六轮HEX SHA-256：`25564D08F0A7486D3FBCA184974EBBAE60568F2F08DCF39113C93F13A2248CEA`。
- 第七轮左弧线航向辨识工程Keil全量构建：0 Error、0 Warning；Code 19056、RO-data 1360、RW-data 248、ZI-data 3568。
- 第七轮HEX SHA-256：`D867BF007132E0160F5C9801D901E26671521187BC06A040A7A49CFFBF2F7435`。
- 第八轮增强左弧辨识工程Keil全量构建：0 Error、0 Warning；Code 19056、RO-data 1360、RW-data 248、ZI-data 3568。
- 第八轮HEX SHA-256：`9BDE046EB5DAAEB25AA90B7475337F30BC5AB378B49066BA8A711D0D287F8F75`。
- 第九轮角速度P环工程Keil全量构建：0 Error、0 Warning；Code 19468、RO-data 1376、RW-data 280、ZI-data 3600。
- 第九轮HEX SHA-256：`633EEE88F5E8C5A2C1FE73DB35081627B537C30F7C4FEF3BAFB8ADF39CA56055`。
- 第十轮前馈6角速度P环工程Keil全量构建：0 Error、0 Warning；Code 19468、RO-data 1376、RW-data 280、ZI-data 3600。
- 第十轮HEX SHA-256：`D8F1E538A21DD4C8E02936A9766B604F29B40BDA1A1655B23E12B2F7E48CF0A1`。
- 第十一轮角速度PI工程Keil全量构建：0 Error、0 Warning；Code 19672、RO-data 1400、RW-data 288、ZI-data 3608。
- 第十一轮HEX SHA-256：`8A49F341981A1E2D40A5F445E3313C10968EB07B27144437C0CFA07238146D18`。
- 第十二轮积分分离角速度PI工程Keil全量构建：0 Error、0 Warning；Code 19704、RO-data 1400、RW-data 288、ZI-data 3616。
- 第十二轮HEX SHA-256：`212C8BA3C05F206D00E9D6EE3644B8279E78FAC18AD29CD1D547D659467C39D2`。
- 第十三轮高激励角速度PI工程Keil全量构建：0 Error、0 Warning；Code 19712、RO-data 1396、RW-data 288、ZI-data 3616。
- 第十三轮HEX SHA-256：`FB9BD82B6C361B3EFE004490D3B8C9D84902594F9B14DCC78BC4A40C29F745DA`。
- 第十四轮高权限角速度PI工程Keil全量构建：0 Error、0 Warning；Code 19712、RO-data 1396、RW-data 288、ZI-data 3616。
- 第十四轮HEX SHA-256：`228D4DCE189D60AA6E0430FB6FE55868AC0A42691680112429833AC16DD01BBB`。
- 第十五轮30°角度P外环工程Keil全量构建：0 Error、0 Warning；Code 20152、RO-data 1424、RW-data 304、ZI-data 3712。
- 第十五轮HEX SHA-256：`69AF77C97BC31D985114270676675FFA7E843E70A3228C65BE1119603A39A9DC`。遥测应显示`mode=20,atgt=30000,akp=50`；`yrt`前段最大8000，接近目标时下降，`arel>=29000`后`state=3`并停车，5000 ms仅为未达到角度时的硬停止。
- 第十五轮实车因减速积分释放被角速度噪声反复触发，仅到`arel=20042`便在5000 ms硬停车；前进87.8 cm、左偏17.3 cm，端点轨迹近似22.3°，该版不冻结。
- 第十六轮修正版工程Keil全量构建：0 Error、0 Warning；Code 20140、RO-data 1424、RW-data 304、ZI-data 3712。`mode=21,akp=100`，仅首次进入减速段释放一次轮速积分，6秒为硬限时。
- 第十六轮HEX SHA-256：`13F9307B8172F59BCEF950F9B462D1E8802406DB62673D7A13034CF97FD83B72`。
- 第十六轮实车在`elapsed=4080,arel=29056`正常提前停车；前进73.4 cm、左偏18.3 cm，端点轨迹近似28.0°，左转30°三环参数冻结。
- 第十七轮右转30°验证版Keil全量构建：0 Error、0 Warning；Code 20276、RO-data 1424、RW-data 304、ZI-data 3712。遥测`mode=22,atgt=-30000,akp=100`，成功条件为`arel<=-29000,elapsed<6000`。
- 第十七轮HEX SHA-256：`0647352C36385027F426C52052806732DC76FB55E9FAB2BF5FF868862304E341`。
- 第十七轮实车在`elapsed=4640,arel=-29033`正常提前停车；前进86.6 cm、右偏32.3 cm，运行平均角速度约-6.18°/s且全部诊断计数为0。端点轨迹受滑移影响，不作为航向角反馈替代值。至此左右30°三环验证均通过。
- 第十八轮高速直线航向保持工程Keil全量构建：0 Error、0 Warning；Code 20176、RO-data 1420、RW-data 304、ZI-data 3712。`mode=23,target=4000,atgt=0,akp=200`，运行5秒且不会因进入角度死区提前停车。
- 第十八轮HEX SHA-256：`B84661758AA8FB6FBEEE5C0FE96D9469774E718D036592DF7A08D5F09BE2C66D`。
- 第十八轮实车前进134.8 cm、右偏4 cm，5000 ms停车时`arel=+205 mdeg`；四轮最终绝对计数`9278/9266/9285/9280`、最大差约0.20%，50个窗口仅1次短暂纠偏且无振荡/PWM饱和，全部诊断计数为0。高速直线航向保持参数冻结。
- 第十九轮原地双向360°工程Keil全量构建：0 Error、0 Warning；Code 20836、RO-data 1424、RW-data 312、ZI-data 3712。`mode=24`按`phase=1`逆时针、`phase=2`停机800 ms、`phase=3`顺时针运行；每圈目标±360°、达到±358°停车/换向，全序列60秒硬限时。
- 第十九轮HEX SHA-256：`56FAA9F6185E53389D853C47D9F90C780FD26EFA8D2588AFA7C934330832EBAE`。
- 第十九轮实车在逆时针第一圈1.2秒时触发`state=6`，`arel=31.838°`；M2/M3已达PWM240且M2反馈降至0，确认零半径横向摩擦导致M2堵转，该版停止使用。
- 第二十轮改为极小半径滚动双向360°：内侧低速反转约12、外侧高速前进55，左右在两圈间交换；`mode=25`、最大角速度35°/s、总硬限时90秒。Keil全量构建0 Error、0 Warning；Code 20880、RO-data 1424、RW-data 312、ZI-data 3712。
- 第二十轮HEX SHA-256：`DC527D98DE9D441109C7F635BF8E113BD5C47020143536669AFF09E67FFECE39`。
- 第二十轮实车在600 ms触发`state=7`，M3内侧低速反转始终无法起步；停机时`arel=22.834°`，外侧M2/M4已正常运动且角速度约58°/s，该版停止使用。
- 第二十一轮改为单侧驱动：内侧两轮强制PWM0并从堵转判据排除，外侧两轮目标50，两圈间交换驱动侧；`mode=26`、最大角速度45°/s、总硬限时60秒。Keil全量构建0 Error、0 Warning；Code 20956、RO-data 1424、RW-data 312、ZI-data 3712。
- 第二十一轮HEX SHA-256：`8B83BB3BC13BD93BA6664BB53AE9E0430A4EAF1E82CB328BF0B865D6C3AFAF3F`。
- 第二十一轮实车完整通过：逆时针约13.0秒到+358.099°，停机800 ms，顺时针约9.9秒到-358.004°，总计23.720秒正常停车；全部故障计数为0。顺/逆时针平均角速度约-35.75/+27.52°/s且PWM240占比较高，当前速度冻结为单侧驱动安全上限。
- 用户复核两圈后车体中心距离起始点约3 cm，其余旋转及800 ms换向停顿基本符合预期；`mode=26`作为当前底盘小半径转向冻结方案，禁止继续提高PWM上限或恢复带载内侧反转。
# Mode73 RDK离线4 m（2026-08-21）

这里的“离线”是指测试时不需要电脑、SSH或终端命令，RDK仍参与控制。RDK安装`mode73_offline_4m.service`后随开机启动，STM32使用`motor_rdk_offline_4m_mode73.hex`。现场流程固定为：第一次PB3开始IMU静止校准，三次短鸣表示校准完成，松开后第二次按PB3才运行4 m。

控制链为RDK V1主动链路 + STM32本地编码器定距/S形停车 + 编码器左右累计差航向校正 + 处理后IMU角速度阻尼。当前没有视觉参与，也不能把航向校正描述成绝对横向位置闭环。PB3再次按下、PB4/PB5、IMU故障、堵转、UART故障或双看门狗超时仍立即停车并锁止。
