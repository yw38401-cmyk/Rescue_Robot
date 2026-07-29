#include "motor_test.h"
#include "tim.h"

/*
 * 本文件只用于架空调试两台底盘电机和两路编码器。
 *
 * 测试方法：
 * 1. 上电后保持两台电机停车，等待外接 KEY_START（PB3）。
 * 2. 每次确认 KEY_START 被按下，只运行一个方向测试。
 * 3. 单步运行 2000 ms 后自动停车，便于观察电机是否可靠起转。
 * 4. 将本次运行期间的编码器增量保存在全局变量中，供 Keil 观察。
 * 5. 再次松开并按下 KEY_START，才进入下一个测试步骤。
 * 6. KEY_RED（PB4）或 KEY_BLUE（PB5）按下会禁止启动；运行中按下
 *    任意一个会锁止停车，本次上电不再允许重新启动。
 *
 * 已确认：M3 为左电机、M4 为右电机，旋转方向均从车体外侧观察。
 * 已确认：M3 编码器接 PC8/PC9，M4 编码器接 PA8/PA9。
 * TODO(硬件)：确认 160/1049（约 15% 占空比）既安全又足以让电机起转，
 *             未检查电流和温升前不得直接提高该数值。
 */
/* TIM3 的比较值上限。所有电机命令都会被限制在此值以内，避免测试时突然全速。 */
#define MOTOR_TEST_PWM_COUNTS       160U
/* 每个方向最多运行 2000 ms，到时无条件停车。 */
#define MOTOR_TEST_RUN_TIME_MS      2000U
/* 三个外接按键电平稳定 30 ms 后才算有效，用于滤除机械触点抖动。 */
#define MOTOR_TEST_KEY_DEBOUNCE_MS   30U
/* 每 10 ms 读取一次 M4 硬件编码器；M3 由 PC8/PC9 双边沿中断实时更新。 */
#define MOTOR_TEST_ENCODER_PERIOD_MS 10U

/*
 * 以下 volatile 全局变量用于 Keil Watch 窗口。
 * volatile 防止编译器将这些调试数据优化掉，也保证每次观察都读取最新值。
 */
/* 当前测试步骤，用于判断正在测试哪台电机、哪个方向，或是否故障。 */
volatile MotorTestStep g_motor_test_step = MOTOR_TEST_STEP_WAITING;
/* true 表示某台电机当前正在 2000 ms 测试窗口内运行。 */
volatile bool g_motor_test_running = false;
/* M3 对应编码器从初始化开始累计的有符号计数，正负号可用于确认方向。 */
volatile int32_t g_motor_test_m3_encoder_total = 0;
/* M4 对应编码器从初始化开始累计的有符号计数，正负号可用于确认方向。 */
volatile int32_t g_motor_test_m4_encoder_total = 0;
/* 最近一个测试步骤内 M3 编码器变化量，用于判断 M3 是否转动及其方向。 */
volatile int32_t g_motor_test_last_m3_delta = 0;
/* 最近一个测试步骤内 M4 编码器变化量，用于判断 M4 是否转动及其方向。 */
volatile int32_t g_motor_test_last_m4_delta = 0;
/* M3 编码器检测到的有效电平变化次数，用于判断线路是否有信号。 */
volatile uint32_t g_motor_test_m3_encoder_edges = 0U;
/* M3 出现同时跨越两个 AB 状态等非法跳变的次数，用于检查漏边沿或噪声。 */
volatile uint32_t g_motor_test_m3_encoder_invalid_transitions = 0U;

/* 记录当前测试步骤开始时刻，用于实现非阻塞的 2000 ms 自动停车。 */
static uint32_t run_started_ms;
/* 记录上次读取编码器的时刻，用于维持约 10 ms 的采样周期。 */
static uint32_t encoder_sample_ms;
/* 保存上一次 TIM1 计数，用当前值减去它得到 M4 本周期增量。 */
static uint16_t previous_m4_encoder;
/* PC8/PC9 上一次 AB 状态，A 位于 bit1，B 位于 bit0。 */
static volatile uint8_t previous_m3_ab_state;
/* GPIO 初始化完成但软件状态尚未同步时禁止中断累计，避免虚假首个计数。 */
static volatile bool m3_encoder_ready = false;
/* 保存某一步开始时 M3 的累计计数，用于计算该步骤最终增量。 */
static int32_t run_start_m3_total;
/* 保存某一步开始时 M4 的累计计数，用于计算该步骤最终增量。 */
static int32_t run_start_m4_total;
typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
  GPIO_PinState raw_state;
  GPIO_PinState stable_state;
  uint32_t changed_ms;
} MotorTestButton;

/* 当前正式硬件定义：PB3 启动、PB4 红方、PB5 蓝方，均为低有效。 */
static MotorTestButton start_button;
static MotorTestButton red_button;
static MotorTestButton blue_button;

/*
 * 正交编码器四状态转换表。
 * 索引为“上一次 AB 状态 << 2 | 当前 AB 状态”。
 * 合法相邻状态产生 +1/-1；未变化或跨越两个状态时产生 0。
 */
static const int8_t m3_quadrature_delta[16] =
{
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

/* 直接读取 PC8/PC9，避免在编码器中断中调用额外的阻塞或耗时操作。 */
static uint8_t MotorTest_ReadM3EncoderState(void)
{
  uint32_t idr = ENC3_A_GPIO_Port->IDR;
  uint8_t state = 0U;

  if ((idr & ENC3_A_Pin) != 0U)
  {
    state |= 2U;
  }
  if ((idr & ENC3_B_Pin) != 0U)
  {
    state |= 1U;
  }
  return state;
}

/*
 * PC8/PC9 双边沿回调：只读取 AB 状态并更新计数，不延时、不打印。
 * EXTI9_5_IRQHandler 由 CubeMX 生成并调用 HAL_GPIO_EXTI_IRQHandler。
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  uint8_t current_state;
  uint8_t transition;
  int8_t delta;

  if ((GPIO_Pin != ENC3_A_Pin) && (GPIO_Pin != ENC3_B_Pin))
  {
    return;
  }
  if (!m3_encoder_ready)
  {
    return;
  }

  current_state = MotorTest_ReadM3EncoderState();
  if (current_state == previous_m3_ab_state)
  {
    return;
  }

  transition = (uint8_t)((previous_m3_ab_state << 2) | current_state);
  delta = m3_quadrature_delta[transition];
  g_motor_test_m3_encoder_edges++;
  if (delta == 0)
  {
    g_motor_test_m3_encoder_invalid_transitions++;
  }
  else
  {
    g_motor_test_m3_encoder_total += delta;
  }
  previous_m3_ab_state = current_state;
}

/*
 * 设置 M3 电机的方向和 PWM。
 * pwm > 0：方向 A；pwm < 0：方向 B；pwm = 0：方向脚全低并停止 PWM。
 * 这里的 A/B 只代表电气方向，不能在实测前称为前进或后退。
 */
static void MotorTest_SetM3(int16_t pwm)
{
  /* duty 只保存非负 PWM 比较值，方向由两个 GPIO 单独决定。 */
  uint16_t duty;

  if (pwm > 0)
  {
    /* IN1 高、IN2 低，选择 M3 的方向 A。 */
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
    /* 正数本身就是需要写入 TIM3_CH1 的占空比。 */
    duty = (uint16_t)pwm;
  }
  else if (pwm < 0)
  {
    /* IN1 低、IN2 高，选择 M3 的方向 B。 */
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_SET);
    /* 定时器比较值不能为负，因此取命令的绝对值。 */
    duty = (uint16_t)(-pwm);
  }
  else
  {
    /* 命令为 0 时先将两个方向脚都拉低，确保 M3 不再被驱动。 */
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
    duty = 0U;
  }

  /* 即使调用者传入更大数值，也强制限制到低速测试上限。 */
  if (duty > MOTOR_TEST_PWM_COUNTS)
  {
    duty = MOTOR_TEST_PWM_COUNTS;
  }
  /* 只有 TIM3 已完成 CubeMX 初始化后才访问寄存器，避免故障处理中空指针访问。 */
  if (htim3.Instance == TIM3)
  {
    /* M3 的 PWM 接在 TIM3_CH1，通过 CCR1 改变占空比。 */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, duty);
  }
}

/*
 * 设置 M4 电机的方向和 PWM。
 * 控制方式与 M3 相同，但 M4 的 PWM 使用 TIM3_CH4。
 */
static void MotorTest_SetM4(int16_t pwm)
{
  uint16_t duty;

  if (pwm > 0)
  {
    /* IN1 高、IN2 低，选择 M4 的方向 A。 */
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
    duty = (uint16_t)pwm;
  }
  else if (pwm < 0)
  {
    /* IN1 低、IN2 高，选择 M4 的方向 B。 */
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);
    duty = (uint16_t)(-pwm);
  }
  else
  {
    /* 命令为 0 时方向脚全低，同时把 PWM 清零。 */
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
    duty = 0U;
  }

  /* 对 M4 使用与 M3 相同的低占空比硬限幅。 */
  if (duty > MOTOR_TEST_PWM_COUNTS)
  {
    duty = MOTOR_TEST_PWM_COUNTS;
  }
  if (htim3.Instance == TIM3)
  {
    /* M4 的 PWM 接在 TIM3_CH4，通过 CCR4 改变占空比。 */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, duty);
  }
}

/*
 * 统一安全停车入口。
 * 测试完成、人工中止、初始化失败和 Error_Handler 都调用这里，
 * 确保两台电机目标均为 0，软件状态也不再显示“正在运行”。
 */
void MotorTest_EmergencyStop(void)
{
  MotorTest_SetM3(0);
  MotorTest_SetM4(0);
  g_motor_test_running = false;
}

/*
 * 单个外接按钮的非阻塞消抖和“按下沿”检测。
 * 只有从稳定松开变成稳定按下时返回一次 true，长按不会反复触发下一步骤。
 */
static bool MotorTest_ButtonUpdate(MotorTestButton *button, uint32_t now)
{
  GPIO_PinState raw = HAL_GPIO_ReadPin(button->port, button->pin);

  if (raw != button->raw_state)
  {
    /* 原始电平发生变化，重新开始计算 30 ms 稳定时间。 */
    button->raw_state = raw;
    button->changed_ms = now;
  }

  /* 原始电平与稳定状态不同，并且已经保持足够长时间，才接受这次变化。 */
  if ((raw != button->stable_state) &&
      ((uint32_t)(now - button->changed_ms) >= MOTOR_TEST_KEY_DEBOUNCE_MS))
  {
    button->stable_state = raw;
    if (button->stable_state == GPIO_PIN_RESET)
    {
      /* 只在确认“新的一次按下”时报告 true。 */
      return true;
    }
  }

  /* 没有新的有效按下事件，主任务不切换测试步骤。 */
  return false;
}

static bool MotorTest_SafetyButtonActive(void)
{
  return (red_button.stable_state == GPIO_PIN_RESET) ||
         (blue_button.stable_state == GPIO_PIN_RESET);
}

/*
 * 每 10 ms 更新 M4 硬件编码器累计值。
 * M3 由 PC8/PC9 EXTI 双边沿回调实时更新，不在此处重复读取。
 * 16 位差值强制转换为 int16_t，可自然处理计数器从 65535 到 0 的回绕。
 * 前提是 10 ms 内计数变化不能超过 32767；本低速测试远低于该范围。
 */
static void MotorTest_UpdateEncoders(uint32_t now)
{
  uint16_t current_m4;

  /* 未到下一个采样周期就立即返回，主循环不会被等待或阻塞。 */
  if ((uint32_t)(now - encoder_sample_ms) < MOTOR_TEST_ENCODER_PERIOD_MS)
  {
    return;
  }
  /* 记录本次采样时间，作为下一个 10 ms 周期的起点。 */
  encoder_sample_ms = now;

  /* M4 已实测对应 TIM1（PA8/PA9）。 */
  current_m4 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  /* 当前计数减上次计数得到本周期增量，再累加到可观察的 32 位变量中。 */
  g_motor_test_m4_encoder_total += (int16_t)(current_m4 - previous_m4_encoder);
  /* 保存当前计数，供下一次采样计算增量。 */
  previous_m4_encoder = current_m4;
}

/*
 * 启动一个指定的电机测试步骤。
 * 启动前先停车、保存编码器起点、清除旧结果，然后只启动目标电机。
 */
static void MotorTest_StartStep(MotorTestStep step, uint32_t now)
{
  /* 切换步骤前先把两台电机都停下，避免方向切换时出现瞬间反接。 */
  MotorTest_EmergencyStop();
  /* 保存两路累计计数，步骤结束时用“结束值减起点”得到本步增量。 */
  run_start_m3_total = g_motor_test_m3_encoder_total;
  run_start_m4_total = g_motor_test_m4_encoder_total;
  /* 清除上一项结果，避免 Keil Watch 窗口误读旧数据。 */
  g_motor_test_last_m3_delta = 0;
  g_motor_test_last_m4_delta = 0;
  /* 公开当前步骤并记录开始时刻，主任务会据此在 2000 ms 后停车。 */
  g_motor_test_step = step;
  run_started_ms = now;

  switch (step)
  {
    case MOTOR_TEST_STEP_M3_DIRECTION_A:
      /* 第一步：只让 M3 按方向 A 低速转动，M4 保持停止。 */
      MotorTest_SetM3((int16_t)MOTOR_TEST_PWM_COUNTS);
      break;
    case MOTOR_TEST_STEP_M3_DIRECTION_B:
      /* 第二步：只让 M3 按相反的方向 B 低速转动。 */
      MotorTest_SetM3(-(int16_t)MOTOR_TEST_PWM_COUNTS);
      break;
    case MOTOR_TEST_STEP_M4_DIRECTION_A:
      /* 第三步：只让 M4 按方向 A 低速转动，M3 保持停止。 */
      MotorTest_SetM4((int16_t)MOTOR_TEST_PWM_COUNTS);
      break;
    case MOTOR_TEST_STEP_M4_DIRECTION_B:
      /* 第四步：只让 M4 按相反的方向 B 低速转动。 */
      MotorTest_SetM4(-(int16_t)MOTOR_TEST_PWM_COUNTS);
      break;
    default:
      /* 收到任何未定义步骤都视为程序错误，立即进入故障并停车。 */
      g_motor_test_step = MOTOR_TEST_STEP_FAULT;
      MotorTest_EmergencyStop();
      return;
  }

  /* 电机命令已经安全写入后，才把运行标志置为 true。 */
  g_motor_test_running = true;
}

/*
 * 根据刚完成的步骤决定下一次 KEY_START 应测试什么。
 * 该函数只计算状态，不直接驱动电机。
 */
static MotorTestStep MotorTest_NextStep(MotorTestStep current)
{
  switch (current)
  {
    case MOTOR_TEST_STEP_WAITING:
      /* 上电等待状态的第一次按键从 M3 方向 A 开始。 */
      return MOTOR_TEST_STEP_M3_DIRECTION_A;
    case MOTOR_TEST_STEP_M3_DIRECTION_A:
      /* M3 方向 A 完成后测试 M3 的反方向。 */
      return MOTOR_TEST_STEP_M3_DIRECTION_B;
    case MOTOR_TEST_STEP_M3_DIRECTION_B:
      /* M3 两个方向完成后开始测试 M4。 */
      return MOTOR_TEST_STEP_M4_DIRECTION_A;
    case MOTOR_TEST_STEP_M4_DIRECTION_A:
      /* M4 方向 A 完成后测试 M4 的反方向。 */
      return MOTOR_TEST_STEP_M4_DIRECTION_B;
    case MOTOR_TEST_STEP_M4_DIRECTION_B:
      /* 四个方向都完成后进入完成状态，不再启动电机。 */
      return MOTOR_TEST_STEP_COMPLETE;
    default:
      /* 已完成、中止或故障状态均不会重新启动，复测需要复位控制器。 */
      return MOTOR_TEST_STEP_COMPLETE;
  }
}

/*
 * 电机测试模块初始化。
 * 由 main.c 在 CubeMX 完成 GPIO 和定时器初始化后调用。
 * 任一 PWM 或编码器启动失败都会停车并返回 false，让 main.c 进入错误处理。
 */
bool MotorTest_Init(void)
{
  /* 第一件事是发出统一停车命令，保证应用启动默认安全。 */
  MotorTest_EmergencyStop();
  /* 确认 TIM3 句柄确实已经初始化，避免访问无效定时器寄存器。 */
  if (htim3.Instance != TIM3)
  {
    g_motor_test_step = MOTOR_TEST_STEP_FAULT;
    return false;
  }
  /* PWM 启动前再次直接清零 CH1/CH4 比较值，防止沿用任何旧占空比。 */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);

  /* 启动 M3 的 TIM3_CH1 PWM；此时比较值为 0，所以引脚不会输出有效驱动。 */
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK)
  {
    g_motor_test_step = MOTOR_TEST_STEP_FAULT;
    MotorTest_EmergencyStop();
    return false;
  }
  /* 启动 M4 的 TIM3_CH4 PWM，同样保持 0 占空比。 */
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)
  {
    g_motor_test_step = MOTOR_TEST_STEP_FAULT;
    MotorTest_EmergencyStop();
    return false;
  }
  /* 启动 TIM1 编码器接口，用于 M4 的 PA8/PA9 硬件正交计数。 */
  if (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK)
  {
    g_motor_test_step = MOTOR_TEST_STEP_FAULT;
    MotorTest_EmergencyStop();
    return false;
  }

  /*
   * GPIO 和 EXTI 已由 CubeMX 初始化。先屏蔽软件累计并同步 PC8/PC9 当前状态，
   * 清除可能残留的挂起位后再允许中断计数，避免把上电电平当成运动。
   */
  m3_encoder_ready = false;
  previous_m3_ab_state = MotorTest_ReadM3EncoderState();
  __HAL_GPIO_EXTI_CLEAR_IT(ENC3_A_Pin | ENC3_B_Pin);
  g_motor_test_m3_encoder_total = 0;
  g_motor_test_m3_encoder_edges = 0U;
  g_motor_test_m3_encoder_invalid_transitions = 0U;
  m3_encoder_ready = true;

  /* 读取 M4 编码器初值，避免第一次计算把上电初始计数误当成运动量。 */
  previous_m4_encoder = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  /* 初始化编码器采样时基。 */
  encoder_sample_ms = HAL_GetTick();
  /* 用真实电平初始化三个按键，防止上电时产生虚假按下沿。 */
  start_button.port = KEY_START_GPIO_Port;
  start_button.pin = KEY_START_Pin;
  start_button.raw_state = HAL_GPIO_ReadPin(start_button.port, start_button.pin);
  start_button.stable_state = start_button.raw_state;
  start_button.changed_ms = encoder_sample_ms;
  red_button.port = KEY_RED_GPIO_Port;
  red_button.pin = KEY_RED_Pin;
  red_button.raw_state = HAL_GPIO_ReadPin(red_button.port, red_button.pin);
  red_button.stable_state = red_button.raw_state;
  red_button.changed_ms = encoder_sample_ms;
  blue_button.port = KEY_BLUE_GPIO_Port;
  blue_button.pin = KEY_BLUE_Pin;
  blue_button.raw_state = HAL_GPIO_ReadPin(blue_button.port, blue_button.pin);
  blue_button.stable_state = blue_button.raw_state;
  blue_button.changed_ms = encoder_sample_ms;
  /* 初始化完成后保持等待状态，只有外接启动键有效按下才启动第一步。 */
  g_motor_test_step = MOTOR_TEST_STEP_WAITING;
  return true;
}

/*
 * 电机测试主任务。
 * main.c 的 while(1) 会持续调用本函数；本函数没有 HAL_Delay，
 * 所有计时都使用 HAL_GetTick，因此随时可以检查按键和执行安全停车。
 */
void MotorTest_Task(void)
{
  /* 获取一次当前毫秒时间，本轮所有超时判断使用同一个时间基准。 */
  uint32_t now = HAL_GetTick();
  bool start_pressed;
  bool red_pressed;
  bool blue_pressed;

  /* 无论电机是否运行，都持续更新编码器，方便手动转轮检查计数方向。 */
  MotorTest_UpdateEncoders(now);
  /* 三个按钮都持续消抖；红/蓝在本测试中只承担安全取消作用。 */
  start_pressed = MotorTest_ButtonUpdate(&start_button, now);
  red_pressed = MotorTest_ButtonUpdate(&red_button, now);
  blue_pressed = MotorTest_ButtonUpdate(&blue_button, now);

  if (red_pressed || blue_pressed)
  {
    MotorTest_EmergencyStop();
    g_motor_test_step = MOTOR_TEST_STEP_ABORTED;
    return;
  }

  if (g_motor_test_running)
  {
    /*
     * 运行中再次按启动键只停车，不锁死状态机。
     * 松开后再次按下仍可进入下一项，避免快速按两次后必须复位。
     */
    if (start_pressed)
    {
      /* 立即清零两台电机输出。 */
      MotorTest_EmergencyStop();
      /* 保存中止前两路编码器实际变化，便于分析是否已经转动。 */
      g_motor_test_last_m3_delta =
          g_motor_test_m3_encoder_total - run_start_m3_total;
      g_motor_test_last_m4_delta =
          g_motor_test_m4_encoder_total - run_start_m4_total;
      return;
    }

    /* PB4/PB5 仍是锁止型安全停车，防止安全键松开后误恢复。 */
    if (MotorTest_SafetyButtonActive())
    {
      MotorTest_EmergencyStop();
      g_motor_test_last_m3_delta =
          g_motor_test_m3_encoder_total - run_start_m3_total;
      g_motor_test_last_m4_delta =
          g_motor_test_m4_encoder_total - run_start_m4_total;
      g_motor_test_step = MOTOR_TEST_STEP_ABORTED;
      return;
    }

    /* 到达 2000 ms 上限后自动结束本步骤，不依赖人工及时按键。 */
    if ((uint32_t)(now - run_started_ms) >= MOTOR_TEST_RUN_TIME_MS)
    {
      /* 先停车，再记录测试数据，保证电机不会因数据处理而延长运行。 */
      MotorTest_EmergencyStop();
      g_motor_test_last_m3_delta =
          g_motor_test_m3_encoder_total - run_start_m3_total;
      g_motor_test_last_m4_delta =
          g_motor_test_m4_encoder_total - run_start_m4_total;
    }
    /* 当前运行步骤尚未结束时不允许切换到下一步骤。 */
    return;
  }

  /* 红/蓝任一按下时禁止启动；全部松开后仅启动键可进入下一步骤。 */
  if (start_pressed && !MotorTest_SafetyButtonActive())
  {
    /* 先根据当前状态计算下一步骤，避免在多个位置分散修改状态机。 */
    MotorTestStep next = MotorTest_NextStep(g_motor_test_step);
    if (next == MOTOR_TEST_STEP_COMPLETE)
    {
      /* 四项完成、中止或异常后锁定为完成，并再次确认输出为 0。 */
      g_motor_test_step = MOTOR_TEST_STEP_COMPLETE;
      MotorTest_EmergencyStop();
    }
    else
    {
      /* 下一项合法时，保存起点并只启动该项对应的一台电机。 */
      MotorTest_StartStep(next, now);
    }
  }
}
