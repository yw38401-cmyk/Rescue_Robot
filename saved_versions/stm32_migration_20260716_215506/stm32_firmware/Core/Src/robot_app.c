/*
 * 智能救援机器人应用程序——用途导向逐行中文注释版
 * 每条注释说明该行在通信、任务状态机、执行机构或安全保护中的实际作用。
 * 原始代码、参数和控制流程均未修改。
 */

// 取得RobotApp对外接口以及CubeMX外设句柄，才能调用应用初始化和主任务。
#include "robot_app.h"
// 取得轮径、PID、引脚和安全阈值等集中配置，避免在控制逻辑里写死硬件参数。
#include "app_config.h"

// 使用浮点绝对值等数学运算，供堵转判断和运动学计算使用。
#include <math.h>
// 使用bool表达在线、携带、故障等二值状态，提升状态机可读性。
#include <stdbool.h>
// 使用确定宽度整数，保证串口协议和定时器数据在编译器间保持一致。
#include <stdint.h>
// 使用abs处理导航速度绝对值，判断是否满足航向保持条件。
#include <stdlib.h>
// 使用memset初始化控制器，并用memcpy在中断和主循环间复制完整帧。
#include <string.h>

// 规定STM32与RDK每帧固定为12字节，解析器据此判断何时收满数据。
#define RDK_FRAME_SIZE 12U
// 规定RDK帧第一个同步字节，用于从连续串口字节流中寻找帧起点。
#define RDK_SOF_1      0xA5U
// 规定RDK帧第二个同步字节，降低普通数据被误认为帧头的概率。
#define RDK_SOF_2      0x5AU

// 建立RDK命令编号与处理分支的对应关系，避免直接比较难懂的十六进制数。
typedef enum {
  // 表示仅维持在线状态、不改变机器人动作的心跳命令。
  RDK_CMD_HEARTBEAT = 0x01,
  // 表示RDK下发线速度、角速度和导航安全标志。
  RDK_CMD_DRIVE     = 0x02,
  // 表示RDK上报视觉识别到的目标种类、置信度、偏差和距离。
  RDK_CMD_TARGET    = 0x03,
  // 表示RDK上报离开起点、夹取、投放或任务完成等离散事件。
  RDK_CMD_EVENT     = 0x04,
  // 预留运行时参数配置命令；当前分支尚未实现具体配置。
  RDK_CMD_CONFIG    = 0x05,
  // 表示上位机要求立即进入故障停车，而不是普通速度为零。
  RDK_CMD_STOP      = 0x06
// 形成可用于switch分派的RdkCommand类型，限制命令语义范围。
} RdkCommand;

// 统一描述视觉和载荷类别，使识别、夹取和投放使用同一套编号。
typedef enum {
  // 表示当前没有有效目标，也用来清空已携带目标记录。
  TARGET_NONE = 0,
  // 表示比赛要求优先完成的普通物资。
  TARGET_NORMAL,
  // 表示普通物资完成后可处理的核心物资。
  TARGET_CORE,
  // 表示必须送往己方人员区域且一次只能携带一个的伤员。
  TARGET_CASUALTY,
  // 表示只能避让、不能作为合法携带物的危险目标。
  TARGET_DANGER
// 形成TargetType类型，保证目标规则判断使用明确类别。
} TargetType;

// 统一RDK上报的任务事件编号，驱动STM32任务状态机。
typedef enum {
  // 通知STM32机器人已离开起点，可进入首件普通物资搜索。
  EVENT_LEFT_START = 1,
  // 通知STM32目标已夹取，用于闭合机械臂并进入运送状态。
  EVENT_ACQUIRED,
  // 通知STM32已完成投放，用于校验区域并累计成绩数量。
  EVENT_DELIVERED,
  // 通知STM32夹取或跟踪失败，用于清空载荷记录并重新搜索。
  EVENT_TARGET_LOST,
  // 通知STM32全部任务完成，用于永久停止驱动并进入完成状态。
  EVENT_ALL_DONE
// 形成RdkEvent类型，供事件处理函数安全地选择动作。
} RdkEvent;

// 为一个字节的导航flags分配独立位，每一位可同时表达一种环境状态。
enum {
  // 要求STM32利用JY901P维持直行航向，修正机械偏差。
  NAV_HOLD_YAW          = 1U << 0,
  // 表示视觉发现前方障碍，STM32会禁止继续向前。
  NAV_OBSTACLE_AHEAD    = 1U << 1,
  // 表示车体位于己方物资区，用于验证普通物资和核心物资投放。
  NAV_IN_OWN_GOODS_ZONE = 1U << 2,
  // 表示车体位于己方人员区，用于验证伤员投放。
  NAV_IN_OWN_HUMAN_ZONE = 1U << 3,
  // 表示车体进入敌方区域，用于禁止前进和拒绝投放确认。
  NAV_IN_ENEMY_ZONE     = 1U << 4
// 结束导航标志位定义，使多个安全信息可以按位组合传输。
};

// 列出机器人从等待、执行、脱困到结束或故障的全部任务阶段。
typedef enum {
  // 上电后的安全等待状态，启动键和RDK在线同时满足前不允许运动。
  STATE_WAIT_START = 0,
  // 启动后的离开起点阶段，允许接收RDK导航速度。
  STATE_LEAVE_START,
  // 首件任务搜索阶段，只允许选择一个普通物资。
  STATE_SEARCH_FIRST_NORMAL,
  // 携带首个普通物资前往己方物资区的阶段。
  STATE_DELIVER_FIRST_NORMAL,
  // 首件任务完成后的通用目标搜索阶段。
  STATE_SEARCH_TARGET,
  // 携带后续物资或伤员前往对应区域的阶段。
  STATE_DELIVER_TARGET,
  // 碰撞或堵转后的临时脱困阶段，由STM32接管速度。
  STATE_COLLISION_RECOVERY,
  // 所有任务完成后的锁定停止状态。
  STATE_FINISHED,
  // 低压、通信失联或紧急停止后的安全故障状态。
  STATE_FAULT
// 形成RobotState类型，作为整套任务状态机的核心状态变量。
} RobotState;

// 把一次RDK运动命令及其时间戳打包，便于统一做超时和安全检查。
typedef struct {
  // 保存RDK要求的底盘前后线速度，单位毫米每秒。
  int16_t linear_mm_s;
  // 保存RDK要求的底盘转向角速度，单位度每秒。
  int16_t angular_deg_s;
  // 携带障碍、区域和航向保持位，供STM32做最终安全裁决。
  uint8_t flags;
  // 记录该数据最后更新时间，用于拒绝过期导航或识别结果。
  uint32_t updated_ms;
// 形成NavigationCommand数据结构，主循环可原子地理解一组导航意图。
} NavigationCommand;

// 把视觉识别结果打包，供目标规则和近距离危险保护共同使用。
typedef struct {
  // 保存视觉目标或任务目标的类别，决定夹取和投放规则。
  TargetType type;
  // 保存视觉置信度，低可信识别不会触发危险目标保护。
  uint8_t confidence;
  // 保存目标相对画面中心的水平偏差，预留给对准控制。
  int16_t horizontal_error_permille;
  // 保存视觉估计距离，用于危险目标近距离停车。
  uint16_t distance_mm;
  // 保存画面中可见目标数量，供任务判断或后续策略使用。
  uint8_t visible_count;
  // 记录该数据最后更新时间，用于拒绝过期导航或识别结果。
  uint32_t updated_ms;
// 形成Perception结构，保存RDK最近一次有效视觉判断。
} Perception;

// 把PID参数和历史状态放在一起，允许左右轮分别维护闭环记忆。
typedef struct {
  // 保存比例增益，使当前速度误差立即影响PWM。
  float kp;
  // 保存积分增益，用于补偿电机静摩擦和长期速度偏差。
  float ki;
  // 保存微分增益，用于抑制速度误差快速变化。
  float kd;
  // 累计历史速度误差，为积分项提供记忆。
  float integral;
  // 保存上一次误差，用于计算误差变化速度。
  float previous_error;
  // 保存本次PID计算出的有符号PWM。
  float output;
// 形成PIDController结构，可被每个WheelController独立持有。
} PIDController;

// 把单轮的编码器状态、速度目标、反馈和PID组合成完整控制对象。
typedef struct {
  // 保存上次编码器读数，用于计算本周期脉冲增量。
  int32_t last_count;
  // 保存编码器换算出的实际轮速，供PID反馈和堵转检测。
  float measured_mm_s;
  // 保存运动学换算后的单轮目标速度，作为PID设定值。
  float target_mm_s;
  // 让每个车轮拥有独立PID状态，避免左右轮积分和误差互相干扰。
  PIDController pid;
// 形成WheelController结构，使相同控制算法可复用于左右轮。
} WheelController;

// 集中保存左轮编码器、目标速度、实际速度和PID状态。
static WheelController left_wheel;
// 集中保存右轮编码器、目标速度、实际速度和PID状态。
static WheelController right_wheel;

// 作为UART4单字节中断接收缓冲区，每次接收后送入RDK解析器。
static uint8_t rdk_rx_byte;
// 作为UART5单字节中断接收缓冲区，每次接收后送入JY901P解析器。
static uint8_t imu_rx_byte;
// 暂存正在从UART4组装的12字节RDK帧。
static uint8_t rdk_frame[RDK_FRAME_SIZE];
// 保存已校验且等待主循环处理的RDK帧，避免在中断中运行状态机。
static uint8_t rdk_pending_frame[RDK_FRAME_SIZE];
// 在中断和主循环之间标记是否存在尚未处理的RDK帧。
static volatile bool rdk_frame_pending;
// 指出下一个RDK字节应写入帧缓冲区的位置，也反映当前同步进度。
static uint8_t rdk_index;
// 暂存JY901P固定11字节数据帧。
static uint8_t imu_frame[11];
// 指出JY901P帧当前已接收的字节数。
static uint8_t imu_index;

// 保存全局任务阶段，决定是否允许移动以及如何解释RDK事件。
static volatile RobotState robot_state = STATE_WAIT_START;
// 保存进入脱困前的任务阶段，脱困完成后恢复原任务。
static RobotState state_before_recovery = STATE_SEARCH_TARGET;
// 保存RDK最近一次导航命令，主循环在安全检查后执行。
static NavigationCommand nav;
// 保存RDK最近一次视觉结果，供危险目标和首件规则判断。
static Perception perception;

// 保存JY901P最新航向角，供直行航向闭环使用。
static volatile float imu_yaw_deg;
// 标记是否至少收到过一帧有效角度数据，防止使用未初始化航向。
static volatile bool imu_yaw_valid;
// 记录最近有效IMU帧时间，超时后禁用航向保持。
static volatile uint32_t last_imu_ms;
// 标记系统是否曾收到有效RDK命令，未握手时启动键不能启动车辆。
static bool rdk_seen;
// 记录最后一帧有效RDK命令时间，通信超时后触发故障停车。
static uint32_t last_rdk_ms;

// 区分赛前等待与已启动阶段，避免赛前低压或通信逻辑误动作。
static bool game_started;
// 作为电机总使能软件闸门，故障时即使存在旧目标也不会输出PWM。
static bool drive_output_enabled;
// 记录强制首件普通物资规则是否已经完成。
static bool first_normal_delivered;
// 记录状态机是否认为夹爪当前有载荷，防止重复确认夹取。
static bool carrying;
// 记录当前载荷类别，投放时必须与RDK事件和区域一致。
static TargetType carried_type = TARGET_NONE;
// 记录当前携带数量，用于合法性校验和累计投放数量。
static uint8_t carried_count;
// 累计已投放普通物资数量，供完成条件和调试统计使用。
static uint8_t delivered_normal;
// 累计已投放核心物资数量，供完成条件和调试统计使用。
static uint8_t delivered_core;
// 累计已转运伤员数量，供完成条件和调试统计使用。
static uint8_t delivered_casualty;

// 保存速度闭环上次调度基准，维持约10毫秒固定周期。
static uint32_t last_control_ms;
// 记录脱困动作开始时间，用于划分倒车、转向和恢复阶段。
static uint32_t recovery_start_ms;
// 记录疑似堵转开始时间，只有持续超时才触发脱困。
static uint32_t stall_start_ms;
// 决定脱困角速度正负方向，尽量转离发生碰撞的一侧。
static int8_t recovery_turn_sign = 1;

// 保存左舵机当前目标高电平宽度，由TIM5中断读取。
static volatile uint16_t arm_left_pulse_ticks;
// 保存右舵机当前目标高电平宽度，由TIM5中断读取。
static volatile uint16_t arm_right_pulse_ticks;
// 记录当前20毫秒舵机帧内的位置，决定何时拉高和拉低引脚。
static volatile uint16_t arm_pwm_tick;
// 防止重复启动TIM5并标记舵机PWM已经生效。
static bool arm_pwm_started;

// 保存ADC和分压比换算后的整包电池电压。
static float battery_voltage;
// 累计连续低压采样次数，滤除电机启动造成的瞬时压降。
static uint8_t battery_low_samples;
// 限制电池检测为每250毫秒一次，避免主循环频繁阻塞ADC。
static uint32_t last_battery_ms;

// 提供ReadI16LE函数，用于把RDK或IMU的两个小端字节恢复成可表示负数的16位数据。
static int16_t ReadI16LE(const uint8_t *p)
// 以下步骤共同完成“把RDK或IMU的两个小端字节恢复成可表示负数的16位数据”，局部变量和分支仅在该函数内生效。
{
  // 把低字节和高字节合并后按有符号数返回，使负速度和负角度能够正确恢复。
  return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
// ReadI16LE到此完成，控制权返回调用者。
}

// 提供ReadU16LE函数，用于把两个小端字节恢复成距离等无符号16位数据。
static uint16_t ReadU16LE(const uint8_t *p)
// 以下步骤共同完成“把两个小端字节恢复成距离等无符号16位数据”，局部变量和分支仅在该函数内生效。
{
  // 把低字节和高字节合并为无符号数，适合表示距离和计数。
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
// ReadU16LE到此完成，控制权返回调用者。
}

// 提供ClampFloat函数，用于限制浮点控制量，防止速度、积分或修正量越界。
static float ClampFloat(float x, float lo, float hi)
// 以下步骤共同完成“限制浮点控制量，防止速度、积分或修正量越界”，局部变量和分支仅在该函数内生效。
{
  // 输入低于下限时返回下限，阻止控制量继续向危险方向增大。
  if (x < lo) return lo;
  // 输入高于上限时返回上限，阻止控制量超过硬件或算法允许范围。
  if (x > hi) return hi;
  // 输入已在允许范围内，保持原值避免引入额外变化。
  return x;
// ClampFloat到此完成，控制权返回调用者。
}

// 提供ClampI16函数，用于限制整数控制量并安全转换为16位数据。
static int16_t ClampI16(int32_t x, int16_t lo, int16_t hi)
// 以下步骤共同完成“限制整数控制量并安全转换为16位数据”，局部变量和分支仅在该函数内生效。
{
  // 输入低于下限时返回下限，阻止控制量继续向危险方向增大。
  if (x < lo) return lo;
  // 输入高于上限时返回上限，阻止控制量超过硬件或算法允许范围。
  if (x > hi) return hi;
  // 确认范围安全后再缩窄为16位，避免转换溢出。
  return (int16_t)x;
// ClampI16到此完成，控制权返回调用者。
}

// 提供WrapAngleDeg函数，用于消除航向角跨越正负180度时的跳变。
static float WrapAngleDeg(float angle)
// 以下步骤共同完成“消除航向角跨越正负180度时的跳变”，局部变量和分支仅在该函数内生效。
{
  // 将大于180度的角度减去整圈，使航向误差走最短转向方向。
  while (angle > 180.0f) angle -= 360.0f;
  // 将小于负180度的角度加上整圈，使航向误差保持连续。
  while (angle < -180.0f) angle += 360.0f;
  // 返回已经落入负180度到正180度范围的航向误差。
  return angle;
// WrapAngleDeg到此完成，控制权返回调用者。
}

// 提供TimeElapsed函数，用于使用无符号节拍差进行抗溢出的超时判断。
static bool TimeElapsed(uint32_t now, uint32_t since, uint32_t interval)
// 以下步骤共同完成“使用无符号节拍差进行抗溢出的超时判断”，局部变量和分支仅在该函数内生效。
{
  // 利用无符号减法即使HAL节拍回绕也能正确判断间隔是否到达。
  return (uint32_t)(now - since) >= interval;
// TimeElapsed到此完成，控制权返回调用者。
}

// 提供PinIsPressed函数，用于统一读取低电平有效的按键和碰撞开关。
static bool PinIsPressed(GPIO_TypeDef *port, uint16_t pin)
// 以下步骤共同完成“统一读取低电平有效的按键和碰撞开关”，局部变量和分支仅在该函数内生效。
{
  // 把低电平统一解释为按下，匹配上拉输入、按下接地的硬件接法。
  return HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET;
// PinIsPressed到此完成，控制权返回调用者。
}

// 提供StartKeyPressedDebounced函数，用于滤除启动键机械抖动，向主循环提供稳定按键状态。
static bool StartKeyPressedDebounced(void)
// 以下步骤共同完成“滤除启动键机械抖动，向主循环提供稳定按键状态”，局部变量和分支仅在该函数内生效。
{
  // 保存上一次未经消抖的按键电平，用于发现机械触点变化。
  static bool raw_previous;
  // 保存持续稳定30毫秒后的按键状态，主循环只信任该值。
  static bool stable;
  // 记录原始按键最近一次变化时间，作为30毫秒消抖计时起点。
  static uint32_t changed_ms;
  // 保存本次直接读取到的启动键状态，与上次原始状态比较。
  bool raw = PinIsPressed(START_KEY_GPIO_Port, START_KEY_Pin);
  // 保存本次处理使用的系统毫秒时间，保证同一轮判断使用同一时间基准。
  uint32_t now = HAL_GetTick();

  // 原始按键电平一旦变化就重新开始30毫秒计时，因此抖动期间不会立刻改变稳定状态。
  if (raw != raw_previous) {
    // 接受新的原始按键状态，后续变化将重新开始消抖计时。
    raw_previous = raw;
    // 从本次电平变化时刻重新计满30毫秒，过滤机械抖动。
    changed_ms = now;
  // 结束StartKeyPressedDebounced中的当前分支，继续判断或执行后续步骤。
  }
  // 原始电平连续稳定30毫秒后才更新可信按键状态。
  if (TimeElapsed(now, changed_ms, 30U)) stable = raw;
  // 把消抖后的状态交给主循环，避免一次按键产生多次误触发。
  return stable;
// StartKeyPressedDebounced到此完成，控制权返回调用者。
}

// 提供SetState函数，用于集中修改机器人任务状态，供所有状态跳转复用。
static void SetState(RobotState next)
// 以下步骤共同完成“集中修改机器人任务状态，供所有状态跳转复用”，局部变量和分支仅在该函数内生效。
{
  // 让后续运动许可、事件处理和蜂鸣器逻辑立即依据新任务阶段运行。
  robot_state = next;
// SetState到此完成，控制权返回调用者。
}

// 提供Motor_SetOne函数，用于把单侧轮子的有符号PWM转换为方向引脚和TIM3占空比。
static void Motor_SetOne(bool left, int16_t pwm)
// 以下步骤共同完成“把单侧轮子的有符号PWM转换为方向引脚和TIM3占空比”，局部变量和分支仅在该函数内生效。
{
  // 根据left参数选出该侧电机IN1所在端口，使同一套方向逻辑可以复用到左右轮。
  GPIO_TypeDef *in1_port = left ? LEFT_IN1_GPIO_Port : RIGHT_IN1_GPIO_Port;
  // 根据left参数选出该侧电机IN2所在端口，与IN1组合决定正转、反转或停止。
  GPIO_TypeDef *in2_port = left ? LEFT_IN2_GPIO_Port : RIGHT_IN2_GPIO_Port;
  // 选出该侧电机IN1引脚编号，后续可直接写入正确方向控制脚。
  uint16_t in1_pin = left ? LEFT_IN1_Pin : RIGHT_IN1_Pin;
  // 选出该侧电机IN2引脚编号，避免左右轮方向代码重复两份。
  uint16_t in2_pin = left ? LEFT_IN2_Pin : RIGHT_IN2_Pin;
  // 把左右轮映射到TIM3各自PWM通道，最终占空比才会送到正确电机。
  uint32_t channel = left ? MOTOR_LEFT_PWM_CHANNEL : MOTOR_RIGHT_PWM_CHANNEL;
  // 取有符号PWM的绝对值作为占空比，正负号只负责选择电机方向。
  uint16_t magnitude = (uint16_t)((pwm < 0) ? -pwm : pwm);

  // 把PWM绝对值限制到TIM3设定范围，防止比较值越界。
  if (magnitude > MOTOR_PWM_MAX) magnitude = MOTOR_PWM_MAX;
  // 正PWM选择该接线约定下的正转方向。
  if (pwm > 0) {
    // 拉高该方向控制脚，与另一脚组合决定电机转向。
    HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_SET);
    // 拉低该方向控制脚，与另一脚组合决定反转或停止。
    HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
  // 正PWM分支未进入且PWM为负时，切换两个方向脚实现反向旋转。
  } else if (pwm < 0) {
    // 拉低该方向控制脚，与另一脚组合决定反转或停止。
    HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
    // 拉高该方向控制脚，与另一脚组合决定电机转向。
    HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_SET);
  // 结束条件成立分支，并在条件不成立时执行备用处理。
  } else {
    // 拉低该方向控制脚，与另一脚组合决定反转或停止。
    HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
    // 拉低该方向控制脚，与另一脚组合决定反转或停止。
    HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
  // 结束Motor_SetOne中的当前分支，继续判断或执行后续步骤。
  }
  // 把最终PWM写入TIM3对应通道，实际改变该侧电机平均驱动电压。
  __HAL_TIM_SET_COMPARE(&MOTOR_PWM_TIM, channel, magnitude);
// Motor_SetOne到此完成，控制权返回调用者。
}

// 提供Drive_Stop函数，用于同时撤销速度目标、PID积累和实际PWM，立即停止底盘。
static void Drive_Stop(void)
// 以下步骤共同完成“同时撤销速度目标、PID积累和实际PWM，立即停止底盘”，局部变量和分支仅在该函数内生效。
{
  // 更新target_mm_s：保存运动学换算后的单轮目标速度，作为PID设定值；本行把当前计算或事件结果写入该状态。
  left_wheel.target_mm_s = 0.0f;
  // 更新target_mm_s：保存运动学换算后的单轮目标速度，作为PID设定值；本行把当前计算或事件结果写入该状态。
  right_wheel.target_mm_s = 0.0f;
  // 更新integral：累计历史速度误差，为积分项提供记忆；本行把当前计算或事件结果写入该状态。
  left_wheel.pid.integral = 0.0f;
  // 更新integral：累计历史速度误差，为积分项提供记忆；本行把当前计算或事件结果写入该状态。
  right_wheel.pid.integral = 0.0f;
  // 把该侧PID结果变成电机方向和PWM，闭合单轮速度控制回路。
  Motor_SetOne(true, 0);
  // 把该侧PID结果变成电机方向和PWM，闭合单轮速度控制回路。
  Motor_SetOne(false, 0);
// Drive_Stop到此完成，控制权返回调用者。
}

// 提供EnterFault函数，用于在严重异常时禁止驱动并锁定故障状态。
static void EnterFault(void)
// 以下步骤共同完成“在严重异常时禁止驱动并锁定故障状态”，局部变量和分支仅在该函数内生效。
{
  // 初始化期间保持电机总闸关闭，外设未就绪前绝不驱动车轮。
  drive_output_enabled = false;
  // 立即撤销底盘运动，避免旧目标、故障或超时继续驱动电机。
  Drive_Stop();
  // 锁定故障状态，使正常导航不再被允许并启用蜂鸣器报警。
  SetState(STATE_FAULT);
// EnterFault到此完成，控制权返回调用者。
}

// 提供Drive_Command函数，用于把整车线速度和角速度转换为差速左右轮目标速度。
static void Drive_Command(int16_t linear_mm_s, int16_t angular_deg_s)
// 以下步骤共同完成“把整车线速度和角速度转换为差速左右轮目标速度”，局部变量和分支仅在该函数内生效。
{
  // 提供度到弧度的换算系数，使角速度能参与差速运动学计算。
  const float deg_to_rad = 0.01745329252f;
  // 保存换算后的弧度每秒角速度，用于计算左右轮速差。
  float angular_rad_s;
  // 保存差速模型算出的左轮目标速度，限幅后送入左轮PID。
  float left_target;
  // 保存差速模型算出的右轮目标速度，限幅后送入右轮PID。
  float right_target;

  // 限制整车前后速度，避免RDK异常值要求超出底盘能力。
  linear_mm_s = ClampI16(linear_mm_s, -MAX_LINEAR_MM_S, MAX_LINEAR_MM_S);
  // 限制整车转向速度，避免急转造成侧翻、打滑或电机过载。
  angular_deg_s = ClampI16(angular_deg_s, -MAX_ANGULAR_DEG_S, MAX_ANGULAR_DEG_S);
  // 把协议使用的度每秒转换为运动学公式需要的弧度每秒。
  angular_rad_s = (float)angular_deg_s * deg_to_rad;
  // 按差速模型计算左轮速度；正角速度会让左轮相对变慢。
  left_target = (float)linear_mm_s - angular_rad_s * WHEEL_TRACK_MM * 0.5f;
  // 按差速模型计算右轮速度；正角速度会让右轮相对变快。
  right_target = (float)linear_mm_s + angular_rad_s * WHEEL_TRACK_MM * 0.5f;
  // 更新target_mm_s：保存运动学换算后的单轮目标速度，作为PID设定值；本行把当前计算或事件结果写入该状态。
  left_wheel.target_mm_s = ClampFloat(left_target, -MAX_WHEEL_MM_S, MAX_WHEEL_MM_S);
  // 更新target_mm_s：保存运动学换算后的单轮目标速度，作为PID设定值；本行把当前计算或事件结果写入该状态。
  right_wheel.target_mm_s = ClampFloat(right_target, -MAX_WHEEL_MM_S, MAX_WHEEL_MM_S);
// Drive_Command到此完成，控制权返回调用者。
}

// 提供PID_Update函数，用于依据速度误差计算带积分限幅的电机PWM。
static float PID_Update(PIDController *pid, float target, float measured, float dt)
// 以下步骤共同完成“依据速度误差计算带积分限幅的电机PWM”，局部变量和分支仅在该函数内生效。
{
  // 计算本轮目标速度与编码器实测速度的差距，正值表示需要增加驱动力。
  float error = target - measured;
  // 计算误差变化速度，帮助抑制速度快速过冲。
  float derivative = (error - pid->previous_error) / dt;
  // 累积长期速度误差，用于克服摩擦和左右电机不一致。
  pid->integral += error * dt;
  // 限制积分记忆，避免长时间堵转后释放时PWM突然冲高。
  pid->integral = ClampFloat(pid->integral, -260.0f, 260.0f);
  // 合成比例、积分和微分三项，得到本轮所需有符号PWM。
  pid->output = pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;
  // 限制PID输出到电机PWM硬件允许范围。
  pid->output = ClampFloat(pid->output, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
  // 保存当前误差，供下一周期计算微分项。
  pid->previous_error = error;
  // 把限幅后的有符号PWM交给单侧电机驱动函数。
  return pid->output;
// PID_Update到此完成，控制权返回调用者。
}

// 提供EncoderDelta16函数，用于读取编码器增量并兼容16位计数器回绕。
static int32_t EncoderDelta16(TIM_HandleTypeDef *timer, int32_t *last)
// 以下步骤共同完成“读取编码器增量并兼容16位计数器回绕”，局部变量和分支仅在该函数内生效。
{
  // 保存本次处理使用的系统毫秒时间，保证同一轮判断使用同一时间基准。
  int32_t now = (int32_t)(uint16_t)__HAL_TIM_GET_COUNTER(timer);
  // 保存本控制周期编码器脉冲变化量，正负号表示轮子方向。
  int16_t delta = (int16_t)((uint16_t)now - (uint16_t)*last);
  // 保存当前编码器读数，下个10毫秒周期用它计算新增脉冲。
  *last = now;
  // 返回本周期编码器增量，供轮速换算使用。
  return delta;
// EncoderDelta16到此完成，控制权返回调用者。
}

// 提供Motor_Control10ms函数，用于每10毫秒测量轮速并更新两侧电机闭环输出。
static void Motor_Control10ms(void)
// 以下步骤共同完成“每10毫秒测量轮速并更新两侧电机闭环输出”，局部变量和分支仅在该函数内生效。
{
  // 用于由车轮直径计算轮周长。
  const float pi = 3.14159265359f;
  // 把控制周期转换为秒，供速度换算和PID积分微分使用。
  const float dt = (float)CONTROL_PERIOD_MS / 1000.0f;
  // 表示每个编码器计数对应的轮缘距离，用于把脉冲换成毫米。
  const float mm_per_count = (pi * WHEEL_DIAMETER_MM) / ENCODER_COUNTS_PER_WHEEL_REV;
  // 保存左编码器本周期增量，用于计算左轮实际速度。
  int32_t dl = EncoderDelta16(&MOTOR_LEFT_ENCODER_TIM, &left_wheel.last_count);
  // 保存右编码器本周期增量，用于计算右轮实际速度。
  int32_t dr = EncoderDelta16(&MOTOR_RIGHT_ENCODER_TIM, &right_wheel.last_count);

  // 把左轮脉冲增量换算为毫米每秒，作为左轮PID反馈。
  left_wheel.measured_mm_s = (float)dl * mm_per_count / dt;
  // 把右轮脉冲增量换算为毫米每秒，作为右轮PID反馈。
  right_wheel.measured_mm_s = (float)dr * mm_per_count / dt;

  // 电机总使能关闭时强制进入停止分支，即使目标速度仍非零也不输出。
  if (!drive_output_enabled) {
    // 立即撤销底盘运动，避免旧目标、故障或超时继续驱动电机。
    Drive_Stop();
    // 当前条件无需继续处理，提前退出Motor_Control10ms以避免使用不完整或无效数据。
    return;
  // 结束Motor_Control10ms中的当前分支，继续判断或执行后续步骤。
  }

  // 把该侧PID结果变成电机方向和PWM，闭合单轮速度控制回路。
  Motor_SetOne(true, (int16_t)PID_Update(&left_wheel.pid, left_wheel.target_mm_s,
                                         // 把左轮编码器实测速度和10毫秒采样周期一起送入PID，得到左电机PWM。
                                         left_wheel.measured_mm_s, dt));
  // 把该侧PID结果变成电机方向和PWM，闭合单轮速度控制回路。
  Motor_SetOne(false, (int16_t)PID_Update(&right_wheel.pid, right_wheel.target_mm_s,
                                          // 把右轮编码器实测速度和10毫秒采样周期一起送入PID，得到右电机PWM。
                                          right_wheel.measured_mm_s, dt));
// Motor_Control10ms到此完成，控制权返回调用者。
}

// 提供ServoUsToTicks函数，用于把舵机脉宽换成TIM5软件PWM的10微秒计数。
static uint16_t ServoUsToTicks(uint16_t pulse_us)
// 以下步骤共同完成“把舵机脉宽换成TIM5软件PWM的10微秒计数”，局部变量和分支仅在该函数内生效。
{
  // 保存舵机脉宽对应的软件PWM计数，并接受安全范围限制。
  uint16_t ticks = (uint16_t)(pulse_us / ARM_PWM_TICK_US);
  // 避免脉宽低于约500微秒，减少舵机撞击机械限位的风险。
  if (ticks < 50U) ticks = 50U;
  // 避免脉宽高于约2500微秒，减少舵机堵转和过流风险。
  if (ticks > 250U) ticks = 250U;
  // 保存舵机脉宽对应的软件PWM计数，并接受安全范围限制。
  return ticks;
// ServoUsToTicks到此完成，控制权返回调用者。
}

// 提供Arm_Open函数，用于把两路舵机目标设为释放物体的位置。
static void Arm_Open(void)
// 以下步骤共同完成“把两路舵机目标设为释放物体的位置”，局部变量和分支仅在该函数内生效。
{
  // 更新arm_left_pulse_ticks：保存左舵机当前目标高电平宽度，由TIM5中断读取；本行把当前计算或事件结果写入该状态。
  arm_left_pulse_ticks = ServoUsToTicks(ARM_LEFT_OPEN_US);
  // 更新arm_right_pulse_ticks：保存右舵机当前目标高电平宽度，由TIM5中断读取；本行把当前计算或事件结果写入该状态。
  arm_right_pulse_ticks = ServoUsToTicks(ARM_RIGHT_OPEN_US);
// Arm_Open到此完成，控制权返回调用者。
}

// 提供Arm_Close函数，用于把两路舵机目标设为夹持物体的位置。
static void Arm_Close(void)
// 以下步骤共同完成“把两路舵机目标设为夹持物体的位置”，局部变量和分支仅在该函数内生效。
{
  // 更新arm_left_pulse_ticks：保存左舵机当前目标高电平宽度，由TIM5中断读取；本行把当前计算或事件结果写入该状态。
  arm_left_pulse_ticks = ServoUsToTicks(ARM_LEFT_CLOSE_US);
  // 更新arm_right_pulse_ticks：保存右舵机当前目标高电平宽度，由TIM5中断读取；本行把当前计算或事件结果写入该状态。
  arm_right_pulse_ticks = ServoUsToTicks(ARM_RIGHT_CLOSE_US);
// Arm_Close到此完成，控制权返回调用者。
}

// 提供Arm_Enable函数，用于只启动一次TIM5中断，使机械臂开始持续输出舵机PWM。
static HAL_StatusTypeDef Arm_Enable(void)
// 以下步骤共同完成“只启动一次TIM5中断，使机械臂开始持续输出舵机PWM”，局部变量和分支仅在该函数内生效。
{
  // TIM5已经运行时不重复启动，避免重置舵机周期或返回HAL忙。
  if (arm_pwm_started) return HAL_OK;
  // 从一个完整舵机帧的起点开始，避免首次输出产生残缺脉冲。
  arm_pwm_tick = 0U;
  // 清零TIM5硬件计数器，使第一次软件PWM中断时间可预测。
  __HAL_TIM_SET_COUNTER(&ARM_SOFT_PWM_TIM, 0U);
  // TIM5启动失败就报告HAL错误，阻止机器人在夹爪没有控制信号时进入比赛流程。
  if (HAL_TIM_Base_Start_IT(&ARM_SOFT_PWM_TIM) != HAL_OK) return HAL_ERROR;
  // 记录PWM已经有效，后续调用只调整脉宽而不重启定时器。
  arm_pwm_started = true;
  // 把Arm_Enable得到的判定或计算结果交回调用者，供后续安全决策使用。
  return HAL_OK;
// Arm_Enable到此完成，控制权返回调用者。
}

// 提供Arm_SoftwarePwmISR函数，用于在高频定时中断中生成两路独立的50Hz舵机脉冲。
static void Arm_SoftwarePwmISR(void)
// 以下步骤共同完成“在高频定时中断中生成两路独立的50Hz舵机脉冲”，局部变量和分支仅在该函数内生效。
{
  // 把volatile帧计数复制到局部变量，减少中断中重复访问共享内存。
  uint16_t tick = arm_pwm_tick;
  // 每个20毫秒舵机帧开始时同时产生两路脉冲上升沿。
  if (tick == 0U) {
    // 在舵机帧对应时刻拉高控制线，产生本周期脉冲上升沿。
    HAL_GPIO_WritePin(ARM_LEFT_GPIO_Port, ARM_LEFT_Pin, GPIO_PIN_SET);
    // 在舵机帧对应时刻拉高控制线，产生本周期脉冲上升沿。
    HAL_GPIO_WritePin(ARM_RIGHT_GPIO_Port, ARM_RIGHT_Pin, GPIO_PIN_SET);
  // 结束Arm_SoftwarePwmISR中的当前分支，继续判断或执行后续步骤。
  }
  // 到达左舵机目标计数时结束左路高电平，当前计数值直接决定左舵机角度。
  if (tick == arm_left_pulse_ticks)
    // 在达到目标脉宽时拉低控制线，脉冲宽度决定舵机目标角度。
    HAL_GPIO_WritePin(ARM_LEFT_GPIO_Port, ARM_LEFT_Pin, GPIO_PIN_RESET);
  // 到达右舵机目标计数时结束右路高电平，使两路舵机可在同一帧使用不同角度。
  if (tick == arm_right_pulse_ticks)
    // 在达到目标脉宽时拉低控制线，脉冲宽度决定舵机目标角度。
    HAL_GPIO_WritePin(ARM_RIGHT_GPIO_Port, ARM_RIGHT_Pin, GPIO_PIN_RESET);
  // 推进软件PWM时间轴一个10微秒单位。
  tick++;
  // 达到20毫秒后回到帧起点，从而形成约50Hz舵机信号。
  if (tick >= ARM_PWM_FRAME_TICKS) tick = 0U;
  // 把推进后的时间位置写回共享计数，供下一次TIM5中断继续。
  arm_pwm_tick = tick;
// Arm_SoftwarePwmISR到此完成，控制权返回调用者。
}

// 提供IMU_ParseByte函数，用于从UART5字节流中提取JY901P航向角并标记数据新鲜度。
static void IMU_ParseByte(uint8_t byte)
// 以下步骤共同完成“从UART5字节流中提取JY901P航向角并标记数据新鲜度”，局部变量和分支仅在该函数内生效。
{
  // 累计JY901P前10字节校验和，用于拒绝损坏帧。
  uint8_t sum = 0U;
  // 作为遍历数据字节的循环下标。
  uint8_t i;
  // 未看到JY901P帧头0x55时丢弃字节，避免从错误位置解析。
  if (imu_index == 0U && byte != 0x55U) return;
  // 把当前UART5字节存入帧缓冲并推进接收位置。
  imu_frame[imu_index++] = byte;
  // 11字节尚未收齐时等待后续中断，不提前校验不完整数据。
  if (imu_index < sizeof(imu_frame)) return;
  // 完整帧收齐后复位索引，为下一帧重新寻找帧头。
  imu_index = 0U;
  // 累加前10字节，按照JY901P协议生成接收校验和。
  for (i = 0U; i < 10U; ++i) sum = (uint8_t)(sum + imu_frame[i]);
  // 仅接受校验正确的0x53角度帧，其他数据类型暂不处理。
  if (sum != imu_frame[10] || imu_frame[1] != 0x53U) return;
  // 把JY901P航向原始值换算成度，供底盘直行闭环使用。
  imu_yaw_deg = (float)ReadI16LE(&imu_frame[6]) / 32768.0f * 180.0f;
  // 记录有效航向到达时间，数据过期后停止使用IMU修正。
  last_imu_ms = HAL_GetTick();
  // 允许导航模块使用航向值；上电未收到有效帧前保持禁用。
  imu_yaw_valid = true;
// IMU_ParseByte到此完成，控制权返回调用者。
}

// 提供CRC8函数，用于计算RDK固定帧的CRC8，用于拒绝传输损坏的数据。
static uint8_t CRC8(const uint8_t *data, uint8_t length)
// 以下步骤共同完成“计算RDK固定帧的CRC8，用于拒绝传输损坏的数据”，局部变量和分支仅在该函数内生效。
{
  // 保存CRC8逐字节、逐位运算的中间结果。
  uint8_t crc = 0U;
  // 作为遍历数据字节的循环下标。
  uint8_t i;
  // 作为一个字节内8个位的循环下标。
  uint8_t bit;
  // 逐个处理参与校验的数据字节，保证整个RDK帧都影响CRC。
  for (i = 0U; i < length; ++i) {
    // 把当前协议字节混入CRC状态，使任一字节变化都影响最终校验。
    crc ^= data[i];
    // 逐个处理参与校验的数据字节，保证整个RDK帧都影响CRC。
    for (bit = 0U; bit < 8U; ++bit)
      // 逐位执行多项式0x07运算，得到与RDK端一致的CRC8。
      crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
  // 结束CRC8中的当前分支，继续判断或执行后续步骤。
  }
  // 返回整段数据的CRC8，供接收帧尾比较。
  return crc;
// CRC8到此完成，控制权返回调用者。
}

// 提供CarryRequestIsLegal函数，用于按比赛约束阻止非法类型或数量进入夹取状态。
static bool CarryRequestIsLegal(TargetType type, uint8_t count)
// 以下步骤共同完成“按比赛约束阻止非法类型或数量进入夹取状态”，局部变量和分支仅在该函数内生效。
{
  // 拒绝无目标、危险品和零数量，避免状态机记录不可能的载荷。
  if (type == TARGET_NONE || type == TARGET_DANGER || count == 0U) return false;
  // 首件完成前严格只允许携带一个普通物资，落实比赛顺序规则。
  if (!first_normal_delivered) return type == TARGET_NORMAL && count == 1U;
  // 伤员一次只允许一个，避免RDK错误数量污染任务统计。
  if (type == TARGET_CASUALTY) return count == 1U;
  // 首件完成后其他合法物资最多携带三个。
  return count <= 3U;
// CarryRequestIsLegal到此完成，控制权返回调用者。
}

// 提供CorrectOwnZoneFor函数，用于确认当前物资是否位于与其类型匹配的己方投放区。
static bool CorrectOwnZoneFor(TargetType type, uint8_t flags)
// 以下步骤共同完成“确认当前物资是否位于与其类型匹配的己方投放区”，局部变量和分支仅在该函数内生效。
{
  // 敌方区域永远不能被确认成己方有效投放点。
  if ((flags & NAV_IN_ENEMY_ZONE) != 0U) return false;
  // 伤员只有在己方人员区才能确认投放成功。
  if (type == TARGET_CASUALTY) return (flags & NAV_IN_OWN_HUMAN_ZONE) != 0U;
  // 普通和核心物资只有在己方物资区才能确认投放成功。
  return (flags & NAV_IN_OWN_GOODS_ZONE) != 0U;
// CorrectOwnZoneFor到此完成，控制权返回调用者。
}

// 提供HandleEvent函数，用于把RDK任务事件转换为夹爪动作、计数更新和状态跳转。
static void HandleEvent(const uint8_t *d)
// 以下步骤共同完成“把RDK任务事件转换为夹爪动作、计数更新和状态跳转”，局部变量和分支仅在该函数内生效。
{
  // 把协议事件字节转换为任务事件，供switch选择状态动作。
  RdkEvent event = (RdkEvent)d[0];
  // 保存视觉目标或任务目标的类别，决定夹取和投放规则。
  TargetType type = (TargetType)d[1];
  // 保存RDK报告的夹取或投放数量，用于规则校验。
  uint8_t count = d[2];

  // 根据RDK事件种类选择夹取、投放、丢失或结束处理。
  switch (event) {
  // 收到EVENT_LEFT_START时执行对应任务动作；通知STM32机器人已离开起点，可进入首件普通物资搜索。
  case EVENT_LEFT_START:
    // 只有确实处于离开起点阶段才接受该事件，防止乱序事件跳过任务。
    if (robot_state == STATE_LEAVE_START) SetState(STATE_SEARCH_FIRST_NORMAL);
    // 结束当前命令或事件分支，防止继续落入下一个case误执行。
    break;
  // 收到EVENT_ACQUIRED时执行对应任务动作；通知STM32目标已夹取，用于闭合机械臂并进入运送状态。
  case EVENT_ACQUIRED:
    // 仅在夹爪当前无载荷且目标符合比赛规则时接受夹取成功事件。
    if (!carrying && CarryRequestIsLegal(type, count)) {
      // 更新carrying：记录状态机是否认为夹爪当前有载荷，防止重复确认夹取；本行把当前计算或事件结果写入该状态。
      carrying = true;
      // 更新carried_type：记录当前载荷类别，投放时必须与RDK事件和区域一致；本行把当前计算或事件结果写入该状态。
      carried_type = type;
      // 更新carried_count：记录当前携带数量，用于合法性校验和累计投放数量；本行把当前计算或事件结果写入该状态。
      carried_count = count;
      // 命令夹爪转到夹持位置，与已接受的获取事件保持一致。
      Arm_Close();
      // 切换任务阶段，使后续运动许可和事件规则与当前任务一致。
      SetState(first_normal_delivered ? STATE_DELIVER_TARGET : STATE_DELIVER_FIRST_NORMAL);
    // 结束HandleEvent中的当前分支，继续判断或执行后续步骤。
    }
    // 结束当前命令或事件分支，防止继续落入下一个case误执行。
    break;
  // 收到EVENT_DELIVERED时执行对应任务动作；通知STM32已完成投放，用于校验区域并累计成绩数量。
  case EVENT_DELIVERED:
    // 只有载荷记录、类型、数量和投放区域全部一致才接受投放事件。
    if (carrying && type == carried_type && count == carried_count &&
        // 最后一项要求载荷位于与类别匹配的己方区域，防止错误区域被计为有效投放。
        CorrectOwnZoneFor(carried_type, nav.flags)) {
      // 本次载荷是普通物资时才增加普通物资统计，避免不同目标共用错误计数。
      if (carried_type == TARGET_NORMAL) delivered_normal += carried_count;
      // 本次载荷是核心物资时才增加核心物资统计。
      if (carried_type == TARGET_CORE) delivered_core += carried_count;
      // 本次载荷是伤员时才增加已转运伤员统计。
      if (carried_type == TARGET_CASUALTY) delivered_casualty += carried_count;
      // 首次投放恰好一个普通物资后解除首件任务限制。
      if (!first_normal_delivered && carried_type == TARGET_NORMAL && carried_count == 1U)
        // 更新first_normal_delivered：记录强制首件普通物资规则是否已经完成；本行把当前计算或事件结果写入该状态。
        first_normal_delivered = true;
      // 更新carrying：记录状态机是否认为夹爪当前有载荷，防止重复确认夹取；本行把当前计算或事件结果写入该状态。
      carrying = false;
      // 更新carried_type：记录当前载荷类别，投放时必须与RDK事件和区域一致；本行把当前计算或事件结果写入该状态。
      carried_type = TARGET_NONE;
      // 更新carried_count：记录当前携带数量，用于合法性校验和累计投放数量；本行把当前计算或事件结果写入该状态。
      carried_count = 0U;
      // 命令夹爪转到释放位置，为启动准备或投放后重新搜索目标。
      Arm_Open();
      // 切换任务阶段，使后续运动许可和事件规则与当前任务一致。
      SetState(STATE_SEARCH_TARGET);
    // 结束HandleEvent中的当前分支，继续判断或执行后续步骤。
    }
    // 结束当前命令或事件分支，防止继续落入下一个case误执行。
    break;
  // 收到EVENT_TARGET_LOST时执行对应任务动作；通知STM32夹取或跟踪失败，用于清空载荷记录并重新搜索。
  case EVENT_TARGET_LOST:
    // 更新carrying：记录状态机是否认为夹爪当前有载荷，防止重复确认夹取；本行把当前计算或事件结果写入该状态。
    carrying = false;
    // 更新carried_type：记录当前载荷类别，投放时必须与RDK事件和区域一致；本行把当前计算或事件结果写入该状态。
    carried_type = TARGET_NONE;
    // 更新carried_count：记录当前携带数量，用于合法性校验和累计投放数量；本行把当前计算或事件结果写入该状态。
    carried_count = 0U;
    // 命令夹爪转到释放位置，为启动准备或投放后重新搜索目标。
    Arm_Open();
    // 切换任务阶段，使后续运动许可和事件规则与当前任务一致。
    SetState(first_normal_delivered ? STATE_SEARCH_TARGET : STATE_SEARCH_FIRST_NORMAL);
    // 结束当前命令或事件分支，防止继续落入下一个case误执行。
    break;
  // 收到EVENT_ALL_DONE时执行对应任务动作；通知STM32全部任务完成，用于永久停止驱动并进入完成状态。
  case EVENT_ALL_DONE:
    // 初始化期间保持电机总闸关闭，外设未就绪前绝不驱动车轮。
    drive_output_enabled = false;
    // 立即撤销底盘运动，避免旧目标、故障或超时继续驱动电机。
    Drive_Stop();
    // 切换任务阶段，使后续运动许可和事件规则与当前任务一致。
    SetState(STATE_FINISHED);
    // 结束当前命令或事件分支，防止继续落入下一个case误执行。
    break;
  // 任何未定义编号都进入此分支，避免把未知协议数据当成合法动作。
  default:
    // 结束当前命令或事件分支，防止继续落入下一个case误执行。
    break;
  // 结束HandleEvent中的当前分支，继续判断或执行后续步骤。
  }
// HandleEvent到此完成，控制权返回调用者。
}

// 提供HandleRdkFrame函数，用于解释通过CRC校验的RDK命令并刷新通信在线时间。
static bool HandleRdkFrame(const uint8_t *f)
// 以下步骤共同完成“解释通过CRC校验的RDK命令并刷新通信在线时间”，局部变量和分支仅在该函数内生效。
{
  // 跳过两字节帧头、保留字节和命令字，让d直接指向七字节有效载荷。
  const uint8_t *d = &f[4];
  // 保存本次处理使用的系统毫秒时间，保证同一轮判断使用同一时间基准。
  uint32_t now = HAL_GetTick();

  // 根据RDK命令编号选择心跳、运动、视觉、事件或急停处理。
  switch ((RdkCommand)f[3]) {
  // 收到RDK_CMD_HEARTBEAT时执行对应任务动作；表示仅维持在线状态、不改变机器人动作的心跳命令。
  case RDK_CMD_HEARTBEAT:
    // 结束当前命令或事件分支，防止继续落入下一个case误执行。
    break;
  // 收到RDK_CMD_DRIVE时执行对应任务动作；表示RDK下发线速度、角速度和导航安全标志。
  case RDK_CMD_DRIVE:
    // 更新linear_mm_s：保存RDK要求的底盘前后线速度，单位毫米每秒；本行把当前计算或事件结果写入该状态。
    nav.linear_mm_s = ReadI16LE(&d[0]);
    // 更新angular_deg_s：保存RDK要求的底盘转向角速度，单位度每秒；本行把当前计算或事件结果写入该状态。
    nav.angular_deg_s = ReadI16LE(&d[2]);
    // 更新flags：携带障碍、区域和航向保持位，供STM32做最终安全裁决；本行把当前计算或事件结果写入该状态。
    nav.flags = d[4];
    // 更新updated_ms：记录该数据最后更新时间，用于拒绝过期导航或识别结果；本行把当前计算或事件结果写入该状态。
    nav.updated_ms = now;
    // 结束当前命令或事件分支，防止继续落入下一个case误执行。
    break;
  // 收到RDK_CMD_TARGET时执行对应任务动作；表示RDK上报视觉识别到的目标种类、置信度、偏差和距离。
  case RDK_CMD_TARGET:
    // 更新type：保存视觉目标或任务目标的类别，决定夹取和投放规则；本行把当前计算或事件结果写入该状态。
    perception.type = (TargetType)d[0];
    // 更新confidence：保存视觉置信度，低可信识别不会触发危险目标保护；本行把当前计算或事件结果写入该状态。
    perception.confidence = d[1];
    // 更新horizontal_error_permille：保存目标相对画面中心的水平偏差，预留给对准控制；本行把当前计算或事件结果写入该状态。
    perception.horizontal_error_permille = ReadI16LE(&d[2]);
    // 更新distance_mm：保存视觉估计距离，用于危险目标近距离停车；本行把当前计算或事件结果写入该状态。
    perception.distance_mm = ReadU16LE(&d[4]);
    // 更新visible_count：保存画面中可见目标数量，供任务判断或后续策略使用；本行把当前计算或事件结果写入该状态。
    perception.visible_count = d[6];
    // 更新updated_ms：记录该数据最后更新时间，用于拒绝过期导航或识别结果；本行把当前计算或事件结果写入该状态。
    perception.updated_ms = now;
    // 结束当前命令或事件分支，防止继续落入下一个case误执行。
    break;
  // 收到RDK_CMD_EVENT时执行对应任务动作；表示RDK上报离开起点、夹取、投放或任务完成等离散事件。
  case RDK_CMD_EVENT:
    // 把事件载荷交给任务状态机，使夹取、投放和完成消息转化为实际动作。
    HandleEvent(d);
    // 结束当前命令或事件分支，防止继续落入下一个case误执行。
    break;
  // 收到RDK_CMD_CONFIG时执行对应任务动作；预留运行时参数配置命令；当前分支尚未实现具体配置。
  case RDK_CMD_CONFIG:
    // 结束当前命令或事件分支，防止继续落入下一个case误执行。
    break;
  // 收到RDK_CMD_STOP时执行对应任务动作；表示上位机要求立即进入故障停车，而不是普通速度为零。
  case RDK_CMD_STOP:
    // 发现不可继续安全运行的情况后关闭驱动并进入故障报警。
    EnterFault();
    // 结束当前命令或事件分支，防止继续落入下一个case误执行。
    break;
  // 任何未定义编号都进入此分支，避免把未知协议数据当成合法动作。
  default:
    // 向调用者报告条件不成立、数据无效或当前没有检测到事件。
    return false;
  // 结束HandleRdkFrame中的当前分支，继续判断或执行后续步骤。
  }

  // 完成协议握手标记，使启动键具备启动车辆的前提条件。
  rdk_seen = true;
  // 刷新控制链路看门狗时间，后续超时将触发故障停车。
  last_rdk_ms = now;
  // 告诉调用者该RDK命令已识别并完成处理。
  return true;
// HandleRdkFrame到此完成，控制权返回调用者。
}

// 提供RDK_ParseByte函数，用于从UART4字节流同步帧头、收满12字节并提交有效帧。
static void RDK_ParseByte(uint8_t byte)
// 以下步骤共同完成“从UART4字节流同步帧头、收满12字节并提交有效帧”，局部变量和分支仅在该函数内生效。
{
  // 尚未开始组帧且当前字节不是0xA5时直接丢弃，持续在字节流中寻找真实帧头。
  if (rdk_index == 0U && byte != RDK_SOF_1) return;
  // 第二个帧头不匹配时尝试把当前0xA5当作新帧起点，提高重新同步速度。
  if (rdk_index == 1U && byte != RDK_SOF_2) {
    // 更新rdk_index：指出下一个RDK字节应写入帧缓冲区的位置，也反映当前同步进度；本行把当前计算或事件结果写入该状态。
    rdk_index = (byte == RDK_SOF_1) ? 1U : 0U;
    // 当前条件无需继续处理，提前退出RDK_ParseByte以避免使用不完整或无效数据。
    return;
  // 结束RDK_ParseByte中的当前分支，继续判断或执行后续步骤。
  }
  // 按顺序保存UART4字节并推进固定帧接收位置。
  rdk_frame[rdk_index++] = byte;
  // 当前帧不足12字节时等待下次UART中断，避免对残缺帧计算CRC。
  if (rdk_index < RDK_FRAME_SIZE) return;
  // 一帧收满后复位索引，为下一帧重新同步。
  rdk_index = 0U;
  // 只有CRC正确且单帧邮箱空闲时才提交，损坏帧或来不及处理的新帧会被丢弃。
  if (CRC8(rdk_frame, RDK_FRAME_SIZE - 1U) == rdk_frame[RDK_FRAME_SIZE - 1U] &&
      // 还要求主循环邮箱为空，防止新帧覆盖尚未处理的上一帧。
      !rdk_frame_pending) {
    // 把校验通过的完整帧复制到独立缓冲，避免下一帧覆盖。
    memcpy(rdk_pending_frame, rdk_frame, RDK_FRAME_SIZE);
    // 通知主循环有一帧可处理，UART中断无需执行复杂任务逻辑。
    rdk_frame_pending = true;
  // 结束RDK_ParseByte中的当前分支，继续判断或执行后续步骤。
  }
// RDK_ParseByte到此完成，控制权返回调用者。
}

// 提供ProcessPendingRdkFrame函数，用于以极短临界区把中断数据交给主循环安全处理。
static void ProcessPendingRdkFrame(void)
// 以下步骤共同完成“以极短临界区把中断数据交给主循环安全处理”，局部变量和分支仅在该函数内生效。
{
  // 在主循环栈上保存待处理帧副本，使重新开中断后数据不被覆盖。
  uint8_t frame[RDK_FRAME_SIZE];
  // 保存进入临界区前的中断屏蔽状态，退出时只在原本允许中断时恢复。
  uint32_t primask = __get_PRIMASK();
  // 保存临界区内读取到的待处理标志，退出临界区后据此处理帧。
  bool pending;

  // 短暂禁止中断，保证复制待处理标志和帧时不会被UART回调同时修改。
  __disable_irq();
  // 在临界区内取得可靠的待处理状态。
  pending = rdk_frame_pending;
  // 邮箱确有新帧时才复制并清除标志，没有数据时临界区只读取一次状态。
  if (pending) {
    // 复制到主循环局部数组，使恢复中断后接收缓冲可立即复用。
    memcpy(frame, rdk_pending_frame, RDK_FRAME_SIZE);
    // 释放单帧邮箱，允许UART解析器提交下一帧。
    rdk_frame_pending = false;
  // 结束ProcessPendingRdkFrame中的当前分支，继续判断或执行后续步骤。
  }
  // 只有进入前中断原本开启时才恢复，避免破坏上层临界区。
  if (primask == 0U) __enable_irq();

  // 在主循环而非中断中执行命令和状态机，缩短UART中断占用。
  if (pending) (void)HandleRdkFrame(frame);
// ProcessPendingRdkFrame到此完成，控制权返回调用者。
}

// 提供Buzzer_Set函数，用于把故障提示需求转换为蜂鸣器GPIO电平。
static void Buzzer_Set(bool on)
// 以下步骤共同完成“把故障提示需求转换为蜂鸣器GPIO电平”，局部变量和分支仅在该函数内生效。
{
  // 按当前安全或提示状态设置对应GPIO输出。
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
// Buzzer_Set到此完成，控制权返回调用者。
}

// 提供Battery_Task函数，用于每250毫秒换算电池电压，连续低压时触发安全故障。
static void Battery_Task(uint32_t now)
// 以下步骤共同完成“每250毫秒换算电池电压，连续低压时触发安全故障”，局部变量和分支仅在该函数内生效。
{
  // 保存本次直接读取到的启动键状态，与上次原始状态比较。
  uint32_t raw;
  // 根据电池串数计算整包欠压阈值。
  float low_threshold = (float)BATTERY_CELLS * BATTERY_LOW_PER_CELL_V;
  // 距离上次采样不足250毫秒时直接返回，减少ADC阻塞和无意义重复计算。
  if (!TimeElapsed(now, last_battery_ms, 250U)) return;
  // 更新last_battery_ms：限制电池检测为每250毫秒一次，避免主循环频繁阻塞ADC；本行把当前计算或事件结果写入该状态。
  last_battery_ms = now;
  // ADC无法启动时保留上次电压，不用无效数据触发低压保护。
  if (HAL_ADC_Start(&BATTERY_ADC) != HAL_OK) return;
  // ADC在2毫秒内未完成时停止本次转换并放弃样本，避免主循环长期阻塞。
  if (HAL_ADC_PollForConversion(&BATTERY_ADC, 2U) != HAL_OK) {
    // 结束ADC转换并释放外设，下一次250毫秒任务可以重新启动。
    (void)HAL_ADC_Stop(&BATTERY_ADC);
    // 当前条件无需继续处理，提前退出Battery_Task以避免使用不完整或无效数据。
    return;
  // 结束Battery_Task中的当前分支，继续判断或执行后续步骤。
  }
  // 更新raw：保存本次直接读取到的启动键状态，与上次原始状态比较；本行把当前计算或事件结果写入该状态。
  raw = HAL_ADC_GetValue(&BATTERY_ADC);
  // 结束ADC转换并释放外设，下一次250毫秒任务可以重新启动。
  (void)HAL_ADC_Stop(&BATTERY_ADC);
  // 更新battery_voltage：保存ADC和分压比换算后的整包电池电压；本行把当前计算或事件结果写入该状态。
  battery_voltage = ((float)raw * 3.3f / 4095.0f) * BATTERY_DIVIDER_RATIO;
  // 只有换算电压低于整包阈值时才累计低压次数。
  if (battery_voltage < low_threshold) {
    // 低压计数最多累加到10，防止8位计数在长期低压下回绕。
    if (battery_low_samples < 10U) battery_low_samples++;
  // 结束条件成立分支，并在条件不成立时执行备用处理。
  } else {
    // 更新battery_low_samples：累计连续低压采样次数，滤除电机启动造成的瞬时压降；本行把当前计算或事件结果写入该状态。
    battery_low_samples = 0U;
  // 结束Battery_Task中的当前分支，继续判断或执行后续步骤。
  }
  // 比赛开始后连续至少三次低压才故障，兼顾保护和电机瞬时压降抗扰。
  if (game_started && battery_low_samples >= 3U && robot_state != STATE_FINISHED)
    // 发现不可继续安全运行的情况后关闭驱动并进入故障报警。
    EnterFault();
// Battery_Task到此完成，控制权返回调用者。
}

// 提供RdkIsOnline函数，用于依据最后有效帧时间判断上位机控制链路是否仍可信。
static bool RdkIsOnline(uint32_t now)
// 以下步骤共同完成“依据最后有效帧时间判断上位机控制链路是否仍可信”，局部变量和分支仅在该函数内生效。
{
  // 只有收过有效帧且未超过看门狗时间才认为RDK在线。
  return rdk_seen && !TimeElapsed(now, last_rdk_ms, RDK_TIMEOUT_MS);
// RdkIsOnline到此完成，控制权返回调用者。
}

// 提供FrontCollision函数，用于汇总左右碰撞开关，给脱困状态机提供触发条件。
static bool FrontCollision(void)
// 以下步骤共同完成“汇总左右碰撞开关，给脱困状态机提供触发条件”，局部变量和分支仅在该函数内生效。
{
// 只有配置中启用实体碰撞开关时才编译真实GPIO检测逻辑。
#if USE_BUMPER_SWITCHES
  // 把FrontCollision得到的判定或计算结果交回调用者，供后续安全决策使用。
  return PinIsPressed(BUMPER_LEFT_GPIO_Port, BUMPER_LEFT_Pin) ||
         // 读取低电平有效的实体开关，为启动或碰撞判断提供布尔结果。
         PinIsPressed(BUMPER_RIGHT_GPIO_Port, BUMPER_RIGHT_Pin);
// 没有启用碰撞开关时使用固定的安全占位行为，保证工程仍可编译。
#else
  // 向调用者报告条件不成立、数据无效或当前没有检测到事件。
  return false;
// 结束碰撞开关条件编译，后续逻辑与是否安装开关无关。
#endif
// FrontCollision到此完成，控制权返回调用者。
}

// 提供BeginCollisionRecovery函数，用于根据碰撞侧选择转向方向并保存脱困前任务状态。
static void BeginCollisionRecovery(void)
// 以下步骤共同完成“根据碰撞侧选择转向方向并保存脱困前任务状态”，局部变量和分支仅在该函数内生效。
{
// 只有配置中启用实体碰撞开关时才编译真实GPIO检测逻辑。
#if USE_BUMPER_SWITCHES
  // 读取左侧碰撞状态，用于选择向右侧脱困。
  bool left_hit = PinIsPressed(BUMPER_LEFT_GPIO_Port, BUMPER_LEFT_Pin);
  // 读取右侧碰撞状态，用于选择向左侧脱困。
  bool right_hit = PinIsPressed(BUMPER_RIGHT_GPIO_Port, BUMPER_RIGHT_Pin);
  // 更新recovery_turn_sign：决定脱困角速度正负方向，尽量转离发生碰撞的一侧；本行把当前计算或事件结果写入该状态。
  recovery_turn_sign = left_hit && !right_hit ? -1 : 1;
// 没有启用碰撞开关时使用固定的安全占位行为，保证工程仍可编译。
#else
  // 更新recovery_turn_sign：决定脱困角速度正负方向，尽量转离发生碰撞的一侧；本行把当前计算或事件结果写入该状态。
  recovery_turn_sign = 1;
// 结束碰撞开关条件编译，后续逻辑与是否安装开关无关。
#endif
  // 记住当前搜索或投放阶段，脱困结束后继续原任务。
  state_before_recovery = robot_state;
  // 从现在开始计算倒车和转向动作时长。
  recovery_start_ms = HAL_GetTick();
  // 切断普通RDK导航，暂时由STM32脱困流程直接控制底盘。
  SetState(STATE_COLLISION_RECOVERY);
// BeginCollisionRecovery到此完成，控制权返回调用者。
}

// 提供MotorsAreStalled函数，用于比较目标轮速与实际轮速，持续不动时判定底盘卡住。
static bool MotorsAreStalled(uint32_t now)
// 以下步骤共同完成“比较目标轮速与实际轮速，持续不动时判定底盘卡住”，局部变量和分支仅在该函数内生效。
{
  // 表示至少一侧目标轮速较大，只有确实要求运动时才判断堵转。
  bool commanded = fabsf(left_wheel.target_mm_s) > 180.0f ||
                   // 右轮目标超过180毫米每秒也说明底盘确实被要求运动。
                   fabsf(right_wheel.target_mm_s) > 180.0f;
  // 表示两侧编码器速度都很低，用于排除正常低速或原地停止。
  bool not_moving = fabsf(left_wheel.measured_mm_s) < 25.0f &&
                    // 右轮也低于25毫米每秒时，双轮才被认为几乎没有移动。
                    fabsf(right_wheel.measured_mm_s) < 25.0f;
  // 同时满足有较大运动请求和双轮几乎不动时才启动堵转计时。
  if (commanded && not_moving) {
    // 疑似堵转首次出现时记录起点，后续必须持续达到设定时间。
    if (stall_start_ms == 0U) stall_start_ms = now;
    // 把MotorsAreStalled得到的判定或计算结果交回调用者，供后续安全决策使用。
    return TimeElapsed(now, stall_start_ms, STALL_DETECT_MS);
  // 结束MotorsAreStalled中的当前分支，继续判断或执行后续步骤。
  }
  // 运动恢复或进入脱困后清除堵转计时，避免立即再次触发。
  stall_start_ms = 0U;
  // 向调用者报告条件不成立、数据无效或当前没有检测到事件。
  return false;
// MotorsAreStalled到此完成，控制权返回调用者。
}

// 提供StateAllowsDrive函数，用于只允许正常任务状态接受运动命令。
static bool StateAllowsDrive(void)
// 以下步骤共同完成“只允许正常任务状态接受运动命令”，局部变量和分支仅在该函数内生效。
{
  // 开始列出允许接受导航速度的正常任务状态。
  return robot_state == STATE_LEAVE_START ||
         // 首件普通物资搜索阶段需要允许RDK控制底盘。
         robot_state == STATE_SEARCH_FIRST_NORMAL ||
         // 首件普通物资运送阶段需要允许RDK控制底盘。
         robot_state == STATE_DELIVER_FIRST_NORMAL ||
         // 后续目标搜索阶段需要允许RDK控制底盘。
         robot_state == STATE_SEARCH_TARGET ||
         // 后续目标运送阶段需要允许RDK控制底盘；其他状态一律禁止。
         robot_state == STATE_DELIVER_TARGET;
// StateAllowsDrive到此完成，控制权返回调用者。
}

// 提供ApplyNavigationCommand函数，用于在RDK速度上叠加超时、禁区、危险目标和IMU直行保护。
static void ApplyNavigationCommand(uint32_t now)
// 以下步骤共同完成“在RDK速度上叠加超时、禁区、危险目标和IMU直行保护”，局部变量和分支仅在该函数内生效。
{
  // 记住本次直行是否已经锁定参考航向，避免每轮重新取值。
  static bool yaw_hold_active;
  // 保存开始直行时的航向，后续偏差都相对该方向计算。
  static float yaw_reference_deg;
  // 保存经过安全规则裁剪后的线速度，最后送给差速运动学。
  int16_t v = nav.linear_mm_s;
  // 保存RDK角速度并叠加IMU航向修正，最后送给差速运动学。
  int16_t w = nav.angular_deg_s;

  // 状态不允许或速度命令过期时立即停车，防止机器人沿用旧指令失控。
  if (!StateAllowsDrive() || TimeElapsed(now, nav.updated_ms, MOTION_COMMAND_TIMEOUT_MS)) {
    // 立即撤销底盘运动，避免旧目标、故障或超时继续驱动电机。
    Drive_Stop();
    // 当前条件无需继续处理，提前退出ApplyNavigationCommand以避免使用不完整或无效数据。
    return;
  // 结束ApplyNavigationCommand中的当前分支，继续判断或执行后续步骤。
  }
  // 前方障碍或敌方区域只禁止继续前进，仍保留后退脱离能力。
  if ((nav.flags & (NAV_OBSTACLE_AHEAD | NAV_IN_ENEMY_ZONE)) != 0U && v > 0) v = 0;
  // 高置信度危险目标进入300毫米内时禁止继续前进，保留后退能力。
  if (perception.type == TARGET_DANGER && perception.confidence >= 70U &&
      // 距离必须有效且小于300毫米，同时车辆正在前进，才把线速度压到零。
      perception.distance_mm > 0U && perception.distance_mm < 300U && v > 0) v = 0;
  // 首件普通物资完成前开始检查视觉是否正在追逐其他目标。
  if (!first_normal_delivered && perception.confidence >= 70U &&
      // 识别结果若不是空目标也不是普通物资，就属于首件任务阶段不应追逐的类别。
      perception.type != TARGET_NONE && perception.type != TARGET_NORMAL &&
      // 更新robot_state：保存全局任务阶段，决定是否允许移动以及如何解释RDK事件；本行把当前计算或事件结果写入该状态。
      robot_state == STATE_SEARCH_FIRST_NORMAL && v > 0) v = 0;

  // 仅在RDK要求直行、IMU数据新鲜、转向很小且速度足够时启用航向闭环。
  if ((nav.flags & NAV_HOLD_YAW) != 0U && imu_yaw_valid &&
      // 用当前节拍检查持续时间或超时，避免阻塞式延时。
      !TimeElapsed(now, last_imu_ms, IMU_TIMEOUT_MS) && abs(w) <= 5 && abs(v) >= 50) {
    // 保存参考航向与当前航向的最短角度误差。
    float yaw_error;
    // 保存由航向误差产生的角速度修正，并限制最大修正幅度。
    int16_t correction;
    // 本段直行尚未建立参考方向时，用当前航向作为目标。
    if (!yaw_hold_active) {
      // 首次进入直行保持时锁定当前航向，作为本段直线的目标方向。
      yaw_reference_deg = imu_yaw_deg;
      // 标记参考航向已经建立，后续周期不再重复覆盖。
      yaw_hold_active = true;
    // 结束ApplyNavigationCommand中的当前分支，继续判断或执行后续步骤。
    }
    // 计算到参考航向的最短角度误差，避免正负180度处反向修正。
    yaw_error = WrapAngleDeg(yaw_reference_deg - imu_yaw_deg);
    // 按比例生成转向修正并限幅，避免航向闭环抢占RDK控制。
    correction = (int16_t)ClampFloat(2.2f * yaw_error, -65.0f, 65.0f);
    // 把IMU修正叠加到RDK角速度后再次限幅，作为最终转向命令。
    w = ClampI16((int32_t)w + correction, -MAX_ANGULAR_DEG_S, MAX_ANGULAR_DEG_S);
  // 结束条件成立分支，并在条件不成立时执行备用处理。
  } else {
    // 条件不适合直行保持时释放参考航向，下次重新锁定当前方向。
    yaw_hold_active = false;
  // 结束ApplyNavigationCommand中的当前分支，继续判断或执行后续步骤。
  }
  // 把通过全部安全裁决的线速度和角速度送入差速轮速计算。
  Drive_Command(v, w);
// ApplyNavigationCommand到此完成，控制权返回调用者。
}

// 提供RobotApp_Init函数，用于以安全静止状态启动PWM、编码器和两路串口接收。
HAL_StatusTypeDef RobotApp_Init(void)
// 以下步骤共同完成“以安全静止状态启动PWM、编码器和两路串口接收”，局部变量和分支仅在该函数内生效。
{
  // 保存每项HAL外设启动结果，任一步失败都中止初始化。
  HAL_StatusTypeDef status;
  // 清除左轮历史计数、速度和PID记忆，保证上电从确定状态开始。
  memset(&left_wheel, 0, sizeof(left_wheel));
  // 清除右轮历史计数、速度和PID记忆，保证上电从确定状态开始。
  memset(&right_wheel, 0, sizeof(right_wheel));
  // 更新kp：保存比例增益，使当前速度误差立即影响PWM；本行把当前计算或事件结果写入该状态。
  left_wheel.pid.kp = SPEED_KP;
  // 更新ki：保存积分增益，用于补偿电机静摩擦和长期速度偏差；本行把当前计算或事件结果写入该状态。
  left_wheel.pid.ki = SPEED_KI;
  // 更新kd：保存微分增益，用于抑制速度误差快速变化；本行把当前计算或事件结果写入该状态。
  left_wheel.pid.kd = SPEED_KD;
  // 更新kp：保存比例增益，使当前速度误差立即影响PWM；本行把当前计算或事件结果写入该状态。
  right_wheel.pid.kp = SPEED_KP;
  // 更新ki：保存积分增益，用于补偿电机静摩擦和长期速度偏差；本行把当前计算或事件结果写入该状态。
  right_wheel.pid.ki = SPEED_KI;
  // 更新kd：保存微分增益，用于抑制速度误差快速变化；本行把当前计算或事件结果写入该状态。
  right_wheel.pid.kd = SPEED_KD;

  // 初始化期间保持电机总闸关闭，外设未就绪前绝不驱动车轮。
  drive_output_enabled = false;
  // 立即撤销底盘运动，避免旧目标、故障或超时继续驱动电机。
  Drive_Stop();
  // 在达到目标脉宽时拉低控制线，脉冲宽度决定舵机目标角度。
  HAL_GPIO_WritePin(ARM_LEFT_GPIO_Port, ARM_LEFT_Pin, GPIO_PIN_RESET);
  // 在达到目标脉宽时拉低控制线，脉冲宽度决定舵机目标角度。
  HAL_GPIO_WritePin(ARM_RIGHT_GPIO_Port, ARM_RIGHT_Pin, GPIO_PIN_RESET);
  // 根据当前状态更新蜂鸣器输出，不让提示逻辑阻塞主循环。
  Buzzer_Set(false);

  // 更新status：保存每项HAL外设启动结果，任一步失败都中止初始化；本行把当前计算或事件结果写入该状态。
  status = HAL_TIM_PWM_Start(&MOTOR_PWM_TIM, MOTOR_LEFT_PWM_CHANNEL);
  // 上一项外设启动失败时立即返回，阻止在半初始化状态下运行机器人。
  if (status != HAL_OK) return status;
  // 更新status：保存每项HAL外设启动结果，任一步失败都中止初始化；本行把当前计算或事件结果写入该状态。
  status = HAL_TIM_PWM_Start(&MOTOR_PWM_TIM, MOTOR_RIGHT_PWM_CHANNEL);
  // 上一项外设启动失败时立即返回，阻止在半初始化状态下运行机器人。
  if (status != HAL_OK) return status;
  // 更新status：保存每项HAL外设启动结果，任一步失败都中止初始化；本行把当前计算或事件结果写入该状态。
  status = HAL_TIM_Encoder_Start(&MOTOR_LEFT_ENCODER_TIM, TIM_CHANNEL_ALL);
  // 上一项外设启动失败时立即返回，阻止在半初始化状态下运行机器人。
  if (status != HAL_OK) return status;
  // 更新status：保存每项HAL外设启动结果，任一步失败都中止初始化；本行把当前计算或事件结果写入该状态。
  status = HAL_TIM_Encoder_Start(&MOTOR_RIGHT_ENCODER_TIM, TIM_CHANNEL_ALL);
  // 上一项外设启动失败时立即返回，阻止在半初始化状态下运行机器人。
  if (status != HAL_OK) return status;

  // 更新last_count：保存上次编码器读数，用于计算本周期脉冲增量；本行把当前计算或事件结果写入该状态。
  left_wheel.last_count = (int32_t)(uint16_t)__HAL_TIM_GET_COUNTER(&MOTOR_LEFT_ENCODER_TIM);
  // 更新last_count：保存上次编码器读数，用于计算本周期脉冲增量；本行把当前计算或事件结果写入该状态。
  right_wheel.last_count = (int32_t)(uint16_t)__HAL_TIM_GET_COUNTER(&MOTOR_RIGHT_ENCODER_TIM);
  // 更新last_control_ms：保存速度闭环上次调度基准，维持约10毫秒固定周期；本行把当前计算或事件结果写入该状态。
  last_control_ms = HAL_GetTick();

  // 更新status：保存每项HAL外设启动结果，任一步失败都中止初始化；本行把当前计算或事件结果写入该状态。
  status = HAL_UART_Receive_IT(&RDK_UART, &rdk_rx_byte, 1U);
  // 上一项外设启动失败时立即返回，阻止在半初始化状态下运行机器人。
  if (status != HAL_OK) return status;
  // 更新status：保存每项HAL外设启动结果，任一步失败都中止初始化；本行把当前计算或事件结果写入该状态。
  status = HAL_UART_Receive_IT(&IMU_UART, &imu_rx_byte, 1U);
  // 保存每项HAL外设启动结果，任一步失败都中止初始化。
  return status;
// RobotApp_Init到此完成，控制权返回调用者。
}

// 提供RobotApp_Task函数，用于在主循环中调度通信、安全检查、状态机、脱困和10毫秒控制。
void RobotApp_Task(void)
// 以下步骤共同完成“在主循环中调度通信、安全检查、状态机、脱困和10毫秒控制”，局部变量和分支仅在该函数内生效。
{
  // 保存本次处理使用的系统毫秒时间，保证同一轮判断使用同一时间基准。
  uint32_t now = HAL_GetTick();
  // 保存上一轮稳定按键状态，用于只在按下沿启动一次。
  static bool previous_start_key;
  // 保存本轮消抖后的启动键状态。
  bool start_key = StartKeyPressedDebounced();

  // 在主循环处理UART4已校验帧，避免在中断中执行复杂状态机。
  ProcessPendingRdkFrame();
  // 执行低频电池采样和连续欠压保护。
  Battery_Task(now);
  // 只在启动键新按下、仍处等待状态且RDK在线时允许真正启动。
  if (start_key && !previous_start_key && robot_state == STATE_WAIT_START && RdkIsOnline(now)) {
    // 命令夹爪转到释放位置，为启动准备或投放后重新搜索目标。
    Arm_Open();
    // 舵机PWM无法启动说明执行机构未就绪，立即进入故障而不启动车轮。
    if (Arm_Enable() != HAL_OK) {
      // 发现不可继续安全运行的情况后关闭驱动并进入故障报警。
      EnterFault();
    // 结束条件成立分支，并在条件不成立时执行备用处理。
    } else {
      // 更新game_started：区分赛前等待与已启动阶段，避免赛前低压或通信逻辑误动作；本行把当前计算或事件结果写入该状态。
      game_started = true;
      // 更新drive_output_enabled：作为电机总使能软件闸门，故障时即使存在旧目标也不会输出PWM；本行把当前计算或事件结果写入该状态。
      drive_output_enabled = true;
      // 切换任务阶段，使后续运动许可和事件规则与当前任务一致。
      SetState(STATE_LEAVE_START);
    // 结束RobotApp_Task中的当前分支，继续判断或执行后续步骤。
    }
  // 结束RobotApp_Task中的当前分支，继续判断或执行后续步骤。
  }
  // 保存本轮按键状态，下一轮只响应新的按下沿。
  previous_start_key = start_key;

  // 比赛运行期间RDK失联立即故障停车，但完成态和故障态不重复触发。
  if (game_started && robot_state != STATE_FINISHED && robot_state != STATE_FAULT &&
      // 发现不可继续安全运行的情况后关闭驱动并进入故障报警。
      !RdkIsOnline(now)) EnterFault();

  // 正常行驶状态检测到实体碰撞时立即转入脱困，由STM32接管速度。
  if (StateAllowsDrive() && FrontCollision()) BeginCollisionRecovery();
  // 正常行驶状态持续堵转时主动进入脱困，防止电机长期大电流。
  if (StateAllowsDrive() && MotorsAreStalled(now)) {
    // 暂停当前导航并启动STM32本地脱困动作。
    BeginCollisionRecovery();
    // 运动恢复或进入脱困后清除堵转计时，避免立即再次触发。
    stall_start_ms = 0U;
  // 结束RobotApp_Task中的当前分支，继续判断或执行后续步骤。
  }

  // 脱困状态下忽略普通导航速度，按固定倒车和转向时序动作。
  if (robot_state == STATE_COLLISION_RECOVERY) {
    // 保存进入脱困后的经过时间，用于切换倒车和转向动作。
    uint32_t elapsed = now - recovery_start_ms;
    // 脱困前280毫秒先直线倒车，与障碍物拉开距离。
    if (elapsed < 280U) Drive_Command(-220, 0);
    // 上一阶段已经结束但脱困总时长未到，因此切换为原地转向。
    else if (elapsed < COLLISION_RECOVER_MS)
      // 按碰撞侧选择正负150度每秒原地转向，让车头避开原障碍方向。
      Drive_Command(0, (int16_t)(recovery_turn_sign * 150));
    // 前一条件不成立时执行替代路径，使状态或计数得到正确复位。
    else {
      // 立即撤销底盘运动，避免旧目标、故障或超时继续驱动电机。
      Drive_Stop();
      // 切换任务阶段，使后续运动许可和事件规则与当前任务一致。
      SetState(state_before_recovery);
    // 结束RobotApp_Task中的当前分支，继续判断或执行后续步骤。
    }
  // 结束条件成立分支，并在条件不成立时执行备用处理。
  } else {
    // 非脱困状态执行正常导航，并在下发轮速前统一应用所有安全限制。
    ApplyNavigationCommand(now);
  // 结束RobotApp_Task中的当前分支，继续判断或执行后续步骤。
  }

  // 只有10毫秒控制周期到达时才读编码器和更新PID。
  if (TimeElapsed(now, last_control_ms, CONTROL_PERIOD_MS)) {
    // 按固定周期推进调度基准，减少主循环抖动对PID采样周期的影响。
    last_control_ms += CONTROL_PERIOD_MS;
    // 控制任务落后超过一个周期时丢弃积压，避免连续补算造成PWM突变。
    if ((uint32_t)(now - last_control_ms) > CONTROL_PERIOD_MS) last_control_ms = now;
    // 执行本周期编码器反馈和左右轮PID，更新实际PWM。
    Motor_Control10ms();
  // 结束RobotApp_Task中的当前分支，继续判断或执行后续步骤。
  }
  // 故障状态下以250毫秒节拍间歇鸣叫，其他状态保持静音。
  Buzzer_Set(robot_state == STATE_FAULT && ((now / 250U) & 1U) == 0U);
// RobotApp_Task到此完成，控制权返回调用者。
}

// 提供HAL_UART_RxCpltCallback函数，用于在串口中断中投递收到的字节并立即重新挂接下一字节。
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
// 以下步骤共同完成“在串口中断中投递收到的字节并立即重新挂接下一字节”，局部变量和分支仅在该函数内生效。
{
  // 确认中断来自UART4后，才把接收字节送入RDK协议解析器。
  if (huart == &RDK_UART) {
    // 把UART4刚收到的字节送入RDK帧状态机，逐步寻找帧头并组装完整命令。
    RDK_ParseByte(rdk_rx_byte);
    // 挂接UART4下一字节中断接收，使RDK字节流连续进入解析器。
    (void)HAL_UART_Receive_IT(&RDK_UART, &rdk_rx_byte, 1U);
  // 若中断不是UART4而是UART5，则按JY901P协议处理该字节。
  } else if (huart == &IMU_UART) {
    // 把UART5刚收到的字节送入JY901P解析器，收满有效角度帧后更新航向。
    IMU_ParseByte(imu_rx_byte);
    // 挂接UART5下一字节中断接收，使JY901P字节流连续进入解析器。
    (void)HAL_UART_Receive_IT(&IMU_UART, &imu_rx_byte, 1U);
  // 结束HAL_UART_RxCpltCallback中的当前分支，继续判断或执行后续步骤。
  }
// HAL_UART_RxCpltCallback到此完成，控制权返回调用者。
}

// 提供HAL_UART_ErrorCallback函数，用于清除串口溢出并恢复接收，避免通信因一次错误永久停止。
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
// 以下步骤共同完成“清除串口溢出并恢复接收，避免通信因一次错误永久停止”，局部变量和分支仅在该函数内生效。
{
  // 确认中断来自UART4后，才把接收字节送入RDK协议解析器。
  if (huart == &RDK_UART) {
    // 清除UART因主机来不及取数产生的溢出标志，解除接收阻塞。
    __HAL_UART_CLEAR_OREFLAG(&RDK_UART);
    // 挂接UART4下一字节中断接收，使RDK字节流连续进入解析器。
    (void)HAL_UART_Receive_IT(&RDK_UART, &rdk_rx_byte, 1U);
  // 若发生错误的是UART5，则恢复IMU串口而不影响RDK通信通道。
  } else if (huart == &IMU_UART) {
    // 清除UART因主机来不及取数产生的溢出标志，解除接收阻塞。
    __HAL_UART_CLEAR_OREFLAG(&IMU_UART);
    // 挂接UART5下一字节中断接收，使JY901P字节流连续进入解析器。
    (void)HAL_UART_Receive_IT(&IMU_UART, &imu_rx_byte, 1U);
  // 结束HAL_UART_ErrorCallback中的当前分支，继续判断或执行后续步骤。
  }
// HAL_UART_ErrorCallback到此完成，控制权返回调用者。
}

// 提供HAL_TIM_PeriodElapsedCallback函数，用于把TIM5更新中断转交给舵机软件PWM发生器。
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
// 以下步骤共同完成“把TIM5更新中断转交给舵机软件PWM发生器”，局部变量和分支仅在该函数内生效。
{
  // 只有TIM5更新中断才推进舵机软件PWM，避免误处理其他定时器。
  if (htim == &ARM_SOFT_PWM_TIM) Arm_SoftwarePwmISR();
// HAL_TIM_PeriodElapsedCallback到此完成，控制权返回调用者。
}
