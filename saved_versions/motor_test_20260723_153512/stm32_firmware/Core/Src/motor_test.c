#include "motor_test.h"
#include "tim.h"

/*
 * 本文件只用于架空调试两台底盘电机和两路编码器。
 *
 * 测试方法：
 * 1. 上电后保持两台电机停车，等待 KEY1。
 * 2. 每次确认 KEY1 被按下，只运行一个方向测试。
 * 3. 单步运行 800 ms 后自动停车，防止电机长时间意外运行。
 * 4. 将本次运行期间的编码器增量保存在全局变量中，供 Keil 观察。
 * 5. 再次松开并按下 KEY1，才进入下一个测试步骤。
 *
 * TODO(硬件)：确认 M3 是否为左电机、M4 是否为右电机。
 * TODO(硬件)：车轮悬空后确认两组方向引脚与实际旋转方向的关系。
 * TODO(硬件)：确认 160/1049（约 15% 占空比）既安全又足以让电机起转，
 *             未检查电流和温升前不得直接提高该数值。
 */
/* TIM3 的比较值上限。所有电机命令都会被限制在此值以内，避免测试时突然全速。 */
#define MOTOR_TEST_PWM_COUNTS       160U
/* 每个方向最多运行 800 ms，到时无条件停车。 */
#define MOTOR_TEST_RUN_TIME_MS      800U
/* KEY1 电平稳定 30 ms 后才算有效按键，用于滤除机械触点抖动。 */
#define MOTOR_TEST_KEY_DEBOUNCE_MS   30U
/* 每 10 ms 读取一次编码器，既能观察变化，又不会持续占用主循环。 */
#define MOTOR_TEST_ENCODER_PERIOD_MS 10U

/*
 * 以下 volatile 全局变量用于 Keil Watch 窗口。
 * volatile 防止编译器将这些调试数据优化掉，也保证每次观察都读取最新值。
 */
/* 当前测试步骤，用于判断正在测试哪台电机、哪个方向，或是否故障。 */
volatile MotorTestStep g_motor_test_step = MOTOR_TEST_STEP_WAITING;
/* true 表示某台电机当前正在 800 ms 测试窗口内运行。 */
volatile bool g_motor_test_running = false;
/* M3 对应编码器从初始化开始累计的有符号计数，正负号可用于确认方向。 */
volatile int32_t g_motor_test_m3_encoder_total = 0;
/* M4 对应编码器从初始化开始累计的有符号计数，正负号可用于确认方向。 */
volatile int32_t g_motor_test_m4_encoder_total = 0;
/* 最近一个测试步骤内 M3 编码器变化量，用于判断 M3 是否转动及其方向。 */
volatile int32_t g_motor_test_last_m3_delta = 0;
/* 最近一个测试步骤内 M4 编码器变化量，用于判断 M4 是否转动及其方向。 */
volatile int32_t g_motor_test_last_m4_delta = 0;

/* 记录当前测试步骤开始时刻，用于实现非阻塞的 800 ms 自动停车。 */
static uint32_t run_started_ms;
/* 记录上次读取编码器的时刻，用于维持约 10 ms 的采样周期。 */
static uint32_t encoder_sample_ms;
/* 保存上一次 TIM8 计数，用当前值减去它得到 M3 本周期增量。 */
static uint16_t previous_m3_encoder;
/* 保存上一次 TIM1 计数，用当前值减去它得到 M4 本周期增量。 */
static uint16_t previous_m4_encoder;
/* 保存某一步开始时 M3 的累计计数，用于计算该步骤最终增量。 */
static int32_t run_start_m3_total;
/* 保存某一步开始时 M4 的累计计数，用于计算该步骤最终增量。 */
static int32_t run_start_m4_total;
/* KEY1 最近一次直接读取到的原始电平，低电平表示按下。 */
static GPIO_PinState key_raw_state = GPIO_PIN_SET;
/* KEY1 已通过 30 ms 消抖确认的稳定电平。 */
static GPIO_PinState key_stable_state = GPIO_PIN_SET;
/* 原始按键电平最近一次变化的时刻，用来判断是否已稳定 30 ms。 */
static uint32_t key_changed_ms;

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
 * KEY1 消抖和“按下沿”检测。
 * 只有从稳定松开变成稳定按下时返回一次 true，长按不会反复触发下一步骤。
 */
static bool MotorTest_KeyPressed(uint32_t now)
{
  /* 直接读取 KEY1；本工程配置为上拉输入，因此 RESET 表示按下。 */
  GPIO_PinState raw = HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin);

  if (raw != key_raw_state)
  {
    /* 原始电平发生变化，重新开始计算 30 ms 稳定时间。 */
    key_raw_state = raw;
    key_changed_ms = now;
  }

  /* 原始电平与稳定状态不同，并且已经保持足够长时间，才接受这次变化。 */
  if ((raw != key_stable_state) &&
      ((uint32_t)(now - key_changed_ms) >= MOTOR_TEST_KEY_DEBOUNCE_MS))
  {
    key_stable_state = raw;
    if (key_stable_state == GPIO_PIN_RESET)
    {
      /* 只在确认“新的一次按下”时报告 true。 */
      return true;
    }
  }

  /* 没有新的有效按下事件，主任务不切换测试步骤。 */
  return false;
}

/*
 * 每 10 ms 更新两路编码器累计值。
 * 16 位差值强制转换为 int16_t，可自然处理计数器从 65535 到 0 的回绕。
 * 前提是 10 ms 内计数变化不能超过 32767；本低速测试远低于该范围。
 */
static void MotorTest_UpdateEncoders(uint32_t now)
{
  uint16_t current_m3;
  uint16_t current_m4;

  /* 未到下一个采样周期就立即返回，主循环不会被等待或阻塞。 */
  if ((uint32_t)(now - encoder_sample_ms) < MOTOR_TEST_ENCODER_PERIOD_MS)
  {
    return;
  }
  /* 记录本次采样时间，作为下一个 10 ms 周期的起点。 */
  encoder_sample_ms = now;

  /* 当前硬件映射假定 TIM8 对应 M3、TIM1 对应 M4，仍需架空实测确认。 */
  current_m3 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);
  current_m4 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  /* 当前计数减上次计数得到本周期增量，再累加到可观察的 32 位变量中。 */
  g_motor_test_m3_encoder_total += (int16_t)(current_m3 - previous_m3_encoder);
  g_motor_test_m4_encoder_total += (int16_t)(current_m4 - previous_m4_encoder);
  /* 保存当前计数，供下一次采样计算增量。 */
  previous_m3_encoder = current_m3;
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
  /* 公开当前步骤并记录开始时刻，主任务会据此在 800 ms 后停车。 */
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
 * 根据刚完成的步骤决定下一次 KEY1 应测试什么。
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
  /* 启动 TIM8 编码器接口，用于观察当前假定的 M3 编码器。 */
  if (HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL) != HAL_OK)
  {
    g_motor_test_step = MOTOR_TEST_STEP_FAULT;
    MotorTest_EmergencyStop();
    return false;
  }
  /* 启动 TIM1 编码器接口，用于观察当前假定的 M4 编码器。 */
  if (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK)
  {
    g_motor_test_step = MOTOR_TEST_STEP_FAULT;
    MotorTest_EmergencyStop();
    return false;
  }

  /* 读取两路编码器初值，避免第一次计算把上电初始计数误当成运动量。 */
  previous_m3_encoder = (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);
  previous_m4_encoder = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  /* 初始化编码器采样时基。 */
  encoder_sample_ms = HAL_GetTick();
  /* 用当前真实按键电平初始化消抖状态，防止上电时产生虚假按键。 */
  key_raw_state = HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin);
  key_stable_state = key_raw_state;
  key_changed_ms = encoder_sample_ms;
  /* 初始化完成后保持等待状态，只有 KEY1 有效按下才启动第一步。 */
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
  bool key_pressed;

  /* 无论电机是否运行，都持续更新编码器，方便手动转轮检查计数方向。 */
  MotorTest_UpdateEncoders(now);
  /* 检查本轮是否出现新的、已经消抖的 KEY1 按下事件。 */
  key_pressed = MotorTest_KeyPressed(now);

  if (g_motor_test_running)
  {
    /* 电机运行期间再次按键表示人工中止，优先级高于自动超时。 */
    if (key_pressed)
    {
      /* 立即清零两台电机输出。 */
      MotorTest_EmergencyStop();
      /* 保存中止前两路编码器实际变化，便于分析是否已经转动。 */
      g_motor_test_last_m3_delta =
          g_motor_test_m3_encoder_total - run_start_m3_total;
      g_motor_test_last_m4_delta =
          g_motor_test_m4_encoder_total - run_start_m4_total;
      /* 标记为中止；为防止误启动，之后按键只会进入完成状态。 */
      g_motor_test_step = MOTOR_TEST_STEP_ABORTED;
      return;
    }

    /* 到达 800 ms 上限后自动结束本步骤，不依赖人工及时按键。 */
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

  /* 电机已停车时，新的 KEY1 按下才会请求进入下一步骤。 */
  if (key_pressed)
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
