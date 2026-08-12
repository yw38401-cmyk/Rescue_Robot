#include "motor_forward_20s_test.h"

#include "tim.h"

/*
 * 2S电池双电机台架调试程序
 *
 * 使用方法：
 * 1. 上电后电机保持停止，等待第一次按下PB3；
 * 2. 第一次PB3：以低PWM运行1秒，检查前进方向和编码器符号；
 * 3. 检查通过后等待第二次PB3；
 * 4. 第二次PB3：以100% PWM运行5秒，然后自动停车；
 * 5. 运行中再次按PB3，或按下PB4/PB5，都会立即锁止停车。
 *
 * M3编码器由PC8/PC9双边沿中断进行软件正交解码；
 * M4编码器由TIM1硬件编码器模式计数。
 */
#define MOTOR_FORWARD_20S_DEBOUNCE_MS          30U
#define MOTOR_FORWARD_20S_ENCODER_SAMPLE_MS    10U

#if (MOTOR_FORWARD_20S_M3_DIRECTION != MOTOR_FORWARD_20S_DIRECTION_A) && \
    (MOTOR_FORWARD_20S_M3_DIRECTION != MOTOR_FORWARD_20S_DIRECTION_B)
#error "MOTOR_FORWARD_20S_M3_DIRECTION must be direction A or B"
#endif

#if (MOTOR_FORWARD_20S_M4_DIRECTION != MOTOR_FORWARD_20S_DIRECTION_A) && \
    (MOTOR_FORWARD_20S_M4_DIRECTION != MOTOR_FORWARD_20S_DIRECTION_B)
#error "MOTOR_FORWARD_20S_M4_DIRECTION must be direction A or B"
#endif

#if (MOTOR_FORWARD_20S_CHECK_PWM_COUNTS > MOTOR_FORWARD_20S_PWM_MAX_COUNTS) || \
    (MOTOR_FORWARD_20S_RUN_PWM_COUNTS > MOTOR_FORWARD_20S_PWM_MAX_COUNTS)
#error "Motor PWM command exceeds the TIM3 ARR safety limit"
#endif

typedef struct
{
  /* 最近一次直接读到的按键电平。 */
  GPIO_PinState sampled;
  /* 经过30 ms消抖后确认的稳定电平。 */
  GPIO_PinState stable;
  /* sampled最近一次变化的时间。 */
  uint32_t changed_ms;
} MotorForward20sButton;

volatile MotorForward20sState g_motor_forward_20s_state =
    MOTOR_FORWARD_20S_WAITING_CHECK;
/* 当前阶段已经运行的毫秒数；停车后保留最终值供遥测查看。 */
volatile uint32_t g_motor_forward_20s_elapsed_ms = 0U;
/* 从上电开始累计的两路编码器计数，不会在阶段切换时清零。 */
volatile int32_t g_motor_forward_20s_m3_encoder_total = 0;
volatile int32_t g_motor_forward_20s_m4_encoder_total = 0;
/* 最近一次完整运行阶段的编码器增量，用于判断方向和记录结果。 */
volatile int32_t g_motor_forward_20s_last_m3_delta = 0;
volatile int32_t g_motor_forward_20s_last_m4_delta = 0;
/* M3出现非法正交跳变的次数，可用于判断编码器接触不良或干扰。 */
volatile uint32_t g_motor_forward_20s_m3_invalid_transitions = 0U;
/* 首次中止原因会被锁存，后续按键变化不会覆盖，便于远程排错。 */
volatile MotorForward20sAbortReason g_motor_forward_20s_abort_reason =
    MOTOR_FORWARD_20S_ABORT_NONE;

/* PB3使用软件消抖；PB4/PB5作为安全停车输入，直接读取原始电平。 */
static MotorForward20sButton s_start_button;
/* 当前低速检查或全PWM阶段的开始时间。 */
static uint32_t s_run_started_ms;
/* M4硬件编码器上次读取时间。 */
static uint32_t s_encoder_sample_ms;
/* 两路编码器最后一次发生有效变化的时间，用于500 ms停转保护。 */
static uint32_t s_m3_last_motion_ms;
static uint32_t s_m4_last_motion_ms;
/* TIM1是16位计数器，保存上次数值后用差值累计到32位总计数。 */
static uint16_t s_previous_m4_encoder;
/* 每一运行阶段开始时的总计数，用于计算该阶段净增量。 */
static int32_t s_run_start_m3_total;
static int32_t s_run_start_m4_total;
/* 最近观察到的总计数；变化时刷新last_motion_ms。 */
static int32_t s_observed_m3_total;
static int32_t s_observed_m4_total;
/* M3上一次A/B相组合和解码使能标志，由主循环和中断共同访问。 */
static volatile uint8_t s_previous_m3_ab_state;
static volatile bool s_m3_encoder_ready;

/**
 * @brief  读取M3编码器A/B两相的当前状态。
 * @retval bit1为A相，bit0为B相，范围为0~3。
 */
static uint8_t MotorForward20s_ReadM3EncoderState(void)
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

/**
 * @brief  判断一次M3状态变化是否属于正方向的相邻跳变。
 */
static bool MotorForward20s_IsM3ForwardTransition(uint8_t old_state,
                                                  uint8_t new_state)
{
  if ((old_state == 0U) && (new_state == 2U))
  {
    return true;  /* 00 -> 10 */
  }
  if ((old_state == 2U) && (new_state == 3U))
  {
    return true;  /* 10 -> 11 */
  }
  if ((old_state == 3U) && (new_state == 1U))
  {
    return true;  /* 11 -> 01 */
  }
  if ((old_state == 1U) && (new_state == 0U))
  {
    return true;  /* 01 -> 00 */
  }
  return false;
}

/**
 * @brief  判断一次M3状态变化是否属于反方向的相邻跳变。
 */
static bool MotorForward20s_IsM3ReverseTransition(uint8_t old_state,
                                                  uint8_t new_state)
{
  if ((old_state == 0U) && (new_state == 1U))
  {
    return true;  /* 00 -> 01 */
  }
  if ((old_state == 1U) && (new_state == 3U))
  {
    return true;  /* 01 -> 11 */
  }
  if ((old_state == 3U) && (new_state == 2U))
  {
    return true;  /* 11 -> 10 */
  }
  if ((old_state == 2U) && (new_state == 0U))
  {
    return true;  /* 10 -> 00 */
  }
  return false;
}

/**
 * @brief  M3编码器边沿中断回调。
 * @param  GPIO_Pin 产生中断的GPIO引脚。
 * @note   回调中只查表并累加计数，不延时、不打印串口。
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  uint8_t old_state;
  uint8_t current_state;
  bool is_m3_encoder_pin;
  bool forward_transition;
  bool reverse_transition;

  is_m3_encoder_pin = false;

  if (GPIO_Pin == ENC3_A_Pin)
  {
    is_m3_encoder_pin = true;
  }
  else if (GPIO_Pin == ENC3_B_Pin)
  {
    is_m3_encoder_pin = true;
  }

  if (!is_m3_encoder_pin)
  {
    /* 不是M3编码器的中断，留给系统中的其他EXTI使用。 */
    return;
  }
  if (!s_m3_encoder_ready)
  {
    /* 初始化尚未完成时不计数，避免把上电瞬态当作轮子运动。 */
    return;
  }

  old_state = s_previous_m3_ab_state;
  current_state = MotorForward20s_ReadM3EncoderState();

  if (current_state == old_state)
  {
    /* A/B状态没有变化，可能是共享EXTI回调或重复边沿。 */
    return;
  }

  /*
   * 一个方向的正常顺序：
   * 00 -> 10 -> 11 -> 01 -> 00
   * 状态编号就是：0 -> 2 -> 3 -> 1 -> 0
   */
  forward_transition = MotorForward20s_IsM3ForwardTransition(
      old_state, current_state);

  /*
   * 相反方向的正常顺序：
   * 00 -> 01 -> 11 -> 10 -> 00
   * 状态编号就是：0 -> 1 -> 3 -> 2 -> 0
   */
  reverse_transition = MotorForward20s_IsM3ReverseTransition(
      old_state, current_state);

  if (forward_transition)
  {
    g_motor_forward_20s_m3_encoder_total++;
  }
  else if (reverse_transition)
  {
    g_motor_forward_20s_m3_encoder_total--;
  }
  else
  {
    /* 一次跨过两个状态通常意味着漏边沿、干扰或接线问题。 */
    g_motor_forward_20s_m3_invalid_transitions++;
  }

  /* 保存本次状态，下一次中断时它就是old_state。 */
  s_previous_m3_ab_state = current_state;
}

/**
 * @brief  将PWM数值限制在TIM3 ARR允许范围内。
 * @param  requested_duty 希望设置的PWM计数。
 * @retval 限幅后的非负PWM计数。
 */
static uint16_t MotorForward20s_LimitDuty(uint16_t requested_duty)
{
  uint16_t duty = requested_duty;

  /* TIM3的ARR为1049，比较值不能超过这个范围。 */
  if (duty > MOTOR_FORWARD_20S_PWM_MAX_COUNTS)
  {
    duty = MOTOR_FORWARD_20S_PWM_MAX_COUNTS;
  }
  return duty;
}

/**
 * @brief  设置M3左电机方向和PWM。
 * @param  direction MOTOR_FORWARD_20S_DIRECTION_A或DIRECTION_B。
 * @param  requested_duty PWM计数，0表示停车。
 */
static void MotorForward20s_SetM3(uint8_t direction,
                                  uint16_t requested_duty)
{
  uint16_t duty = MotorForward20s_LimitDuty(requested_duty);

  if (duty == 0U)
  {
    /* 停车时PWM和两个方向脚都清零。 */
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  }
  else if (direction == MOTOR_FORWARD_20S_DIRECTION_A)
  {
    /* 方向A：IN1=1、IN2=0。 */
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  }
  else
  {
    /* 方向B：IN1=0、IN2=1。当前候选前进方向下M3使用方向B。 */
    HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_SET);
  }
  if (htim3.Instance == TIM3)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, duty);
  }
}

/**
 * @brief  设置M4右电机方向和PWM。
 * @param  direction MOTOR_FORWARD_20S_DIRECTION_A或DIRECTION_B。
 * @param  requested_duty PWM计数，0表示停车。
 */
static void MotorForward20s_SetM4(uint8_t direction,
                                  uint16_t requested_duty)
{
  uint16_t duty = MotorForward20s_LimitDuty(requested_duty);

  if (duty == 0U)
  {
    /* 停车时PWM和两个方向脚都清零。 */
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
  }
  else if (direction == MOTOR_FORWARD_20S_DIRECTION_A)
  {
    /* 方向A：IN1=1、IN2=0。当前候选前进方向下M4使用方向A。 */
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
  }
  else
  {
    /* 方向B：IN1=0、IN2=1。 */
    HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);
  }
  if (htim3.Instance == TIM3)
  {
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, duty);
  }
}

/**
 * @brief  安全停止两个电机。
 * @note   同时清零两路PWM，并把四个方向引脚全部拉低。
 */
static void MotorForward20s_StopOutputs(void)
{
  /* duty为0时方向参数不会生效，这里统一传方向A即可。 */
  MotorForward20s_SetM3(MOTOR_FORWARD_20S_DIRECTION_A, 0U);
  MotorForward20s_SetM4(MOTOR_FORWARD_20S_DIRECTION_A, 0U);
}

/**
 * @brief  记录首次中止原因，并进入锁止停车状态。
 */
static void MotorForward20s_Abort(MotorForward20sAbortReason reason)
{
  MotorForward20s_StopOutputs();

  /* 已经进入明确故障状态时，不再把它改写成普通ABORTED。 */
  if (g_motor_forward_20s_state == MOTOR_FORWARD_20S_STALL_FAULT)
  {
    return;
  }
  if (g_motor_forward_20s_state == MOTOR_FORWARD_20S_DIRECTION_FAULT)
  {
    return;
  }
  if (g_motor_forward_20s_state == MOTOR_FORWARD_20S_INIT_FAULT)
  {
    return;
  }

  if (g_motor_forward_20s_abort_reason == MOTOR_FORWARD_20S_ABORT_NONE)
  {
    /* 只保存最先发生的原因，避免停车后的其他低电平掩盖根因。 */
    g_motor_forward_20s_abort_reason = reason;
  }
  g_motor_forward_20s_state = MOTOR_FORWARD_20S_ABORTED;
}

/**
 * @brief  供初始化失败或外部错误处理调用的紧急停车入口。
 */
void MotorForward20s_EmergencyStop(void)
{
  MotorForward20s_Abort(MOTOR_FORWARD_20S_ABORT_EXTERNAL_STOP);
}

/**
 * @brief  对PB3进行30 ms消抖，并且只在“松开到按下”时返回一次true。
 */
static bool MotorForward20s_StartPressedEdge(uint32_t now)
{
  GPIO_PinState sample = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  uint32_t stable_time_ms;

  if (sample != s_start_button.sampled)
  {
    /* 原始电平变化后重新开始30 ms计时。 */
    s_start_button.sampled = sample;
    s_start_button.changed_ms = now;
  }

  /* 原始电平和上一次确认电平相同，说明没有新的按键变化。 */
  if (s_start_button.stable == s_start_button.sampled)
  {
    return false;
  }

  stable_time_ms = (uint32_t)(now - s_start_button.changed_ms);
  if (stable_time_ms < MOTOR_FORWARD_20S_DEBOUNCE_MS)
  {
    /* 尚未稳定满30 ms，继续等待，不接受这次变化。 */
    return false;
  }

  /* 电平保持30 ms后，正式接受本次变化。 */
  s_start_button.stable = s_start_button.sampled;

  if (s_start_button.stable == GPIO_PIN_RESET)
  {
    /* 上拉输入读到低电平，表示PB3产生一次新的按下事件。 */
    return true;
  }

  /* 高电平只表示PB3已经松开，不算新的启动事件。 */
  return false;
}

/**
 * @brief  直接检查PB4/PB5安全按钮的原始低电平。
 * @note   安全按钮不做延迟消抖，优先保证尽快停车。
 */
static MotorForward20sAbortReason MotorForward20s_GetSafetyButtonReason(void)
{
  GPIO_PinState red_pin;
  GPIO_PinState blue_pin;
  bool red_low;
  bool blue_low;

  red_pin = HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin);
  blue_pin = HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin);

  red_low = false;
  blue_low = false;

  if (red_pin == GPIO_PIN_RESET)
  {
    red_low = true;
  }
  if (blue_pin == GPIO_PIN_RESET)
  {
    blue_low = true;
  }

  if (red_low && blue_low)
  {
    return MOTOR_FORWARD_20S_ABORT_RED_BLUE_LOW;
  }
  if (red_low)
  {
    return MOTOR_FORWARD_20S_ABORT_RED_LOW;
  }
  if (blue_low)
  {
    return MOTOR_FORWARD_20S_ABORT_BLUE_LOW;
  }
  return MOTOR_FORWARD_20S_ABORT_NONE;
}

/**
 * @brief  每10 ms读取一次TIM1，累计M4编码器增量。
 * @note   使用int16_t差值，可以正确处理16位计数器自然回绕。
 */
static void MotorForward20s_UpdateEncoders(uint32_t now)
{
  uint16_t current_m4;
  int16_t m4_delta;

  if ((uint32_t)(now - s_encoder_sample_ms) <
      MOTOR_FORWARD_20S_ENCODER_SAMPLE_MS)
  {
    return;
  }

  s_encoder_sample_ms = now;
  current_m4 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  /*
   * 先在16位范围内相减，再转成有符号差值。
   * 例如65535跳到0会得到+1，而不会得到一个很大的负数。
   */
  m4_delta = (int16_t)(current_m4 - s_previous_m4_encoder);
  g_motor_forward_20s_m4_encoder_total += m4_delta;
  s_previous_m4_encoder = current_m4;
}

/**
 * @brief  观察两路编码器是否继续变化，更新时间戳供停转保护使用。
 */
static void MotorForward20s_ObserveMotion(uint32_t now)
{
  int32_t m3 = g_motor_forward_20s_m3_encoder_total;
  int32_t m4 = g_motor_forward_20s_m4_encoder_total;

  if (m3 != s_observed_m3_total)
  {
    s_observed_m3_total = m3;
    s_m3_last_motion_ms = now;
  }
  if (m4 != s_observed_m4_total)
  {
    s_observed_m4_total = m4;
    s_m4_last_motion_ms = now;
  }
}

/**
 * @brief  启动一次低速方向检查或全PWM运行。
 * @param  state CHECK_RUNNING或RUNNING。
 * @param  now 当前HAL毫秒计时。
 */
static void MotorForward20s_StartMotion(MotorForward20sState state,
                                        uint32_t now)
{
  uint16_t pwm_counts;

  if (state == MOTOR_FORWARD_20S_CHECK_RUNNING)
  {
    pwm_counts = MOTOR_FORWARD_20S_CHECK_PWM_COUNTS;
  }
  else
  {
    pwm_counts = MOTOR_FORWARD_20S_RUN_PWM_COUNTS;
  }

  /* 每次开始前先明确停车，再重置本阶段的计时和编码器基准。 */
  MotorForward20s_StopOutputs();
  s_run_started_ms = now;
  g_motor_forward_20s_elapsed_ms = 0U;
  s_run_start_m3_total = g_motor_forward_20s_m3_encoder_total;
  s_run_start_m4_total = g_motor_forward_20s_m4_encoder_total;
  s_observed_m3_total = s_run_start_m3_total;
  s_observed_m4_total = s_run_start_m4_total;
  s_m3_last_motion_ms = now;
  s_m4_last_motion_ms = now;
  g_motor_forward_20s_last_m3_delta = 0;
  g_motor_forward_20s_last_m4_delta = 0;

  /*
   * 当前候选前进组合：M3方向B、M4方向A。
   * 方向和PWM使用两个独立参数，写法与常见教学例程一致。
   */
  MotorForward20s_SetM3(MOTOR_FORWARD_20S_M3_DIRECTION, pwm_counts);
  MotorForward20s_SetM4(MOTOR_FORWARD_20S_M4_DIRECTION, pwm_counts);
  g_motor_forward_20s_state = state;
}

/**
 * @brief  停止本阶段并保存本阶段两路编码器增量。
 */
static void MotorForward20s_FinishMotion(MotorForward20sState next_state,
                                         uint32_t elapsed)
{
  MotorForward20s_StopOutputs();
  /* 用当前总计数减去阶段开始计数，得到本阶段的净增量。 */
  g_motor_forward_20s_elapsed_ms = elapsed;
  g_motor_forward_20s_last_m3_delta =
      g_motor_forward_20s_m3_encoder_total - s_run_start_m3_total;
  g_motor_forward_20s_last_m4_delta =
      g_motor_forward_20s_m4_encoder_total - s_run_start_m4_total;
  g_motor_forward_20s_state = next_state;
}

/**
 * @brief  检查编码器增量符号是否与电机命令方向一致。
 */
static bool MotorForward20s_DirectionMatches(int32_t delta, int direction)
{
  /* 已实测：两路编码器都是方向A为负，方向B为正。 */
  if (direction == MOTOR_FORWARD_20S_DIRECTION_A)
  {
    if (delta < 0)
    {
      return true;
    }
    return false;
  }

  if (direction == MOTOR_FORWARD_20S_DIRECTION_B)
  {
    if (delta > 0)
    {
      return true;
    }
    return false;
  }

  /* direction不是A或B时，按方向不匹配处理。 */
  return false;
}

/**
 * @brief  判断当前是否处于电机实际运行阶段。
 */
static bool MotorForward20s_IsActive(void)
{
  if (g_motor_forward_20s_state == MOTOR_FORWARD_20S_CHECK_RUNNING)
  {
    return true;
  }
  if (g_motor_forward_20s_state == MOTOR_FORWARD_20S_RUNNING)
  {
    return true;
  }
  return false;
}

/**
 * @brief  初始化PWM、编码器和按键状态。
 * @retval true初始化成功；false初始化失败且电机保持停车。
 */
bool MotorForward20s_Init(void)
{
  uint32_t now = HAL_GetTick();

  /* 无论上次因为什么状态结束，重新初始化都先回到安全等待状态。 */
  g_motor_forward_20s_state = MOTOR_FORWARD_20S_WAITING_CHECK;
  g_motor_forward_20s_elapsed_ms = 0U;
  g_motor_forward_20s_abort_reason = MOTOR_FORWARD_20S_ABORT_NONE;
  MotorForward20s_StopOutputs();

  if (htim3.Instance != TIM3)
  {
    /* PWM定时器配置不一致时禁止启动。 */
    g_motor_forward_20s_state = MOTOR_FORWARD_20S_INIT_FAULT;
    return false;
  }
  if (htim1.Instance != TIM1)
  {
    /* M4编码器定时器配置不一致时禁止启动。 */
    g_motor_forward_20s_state = MOTOR_FORWARD_20S_INIT_FAULT;
    return false;
  }

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK)
  {
    g_motor_forward_20s_state = MOTOR_FORWARD_20S_INIT_FAULT;
    MotorForward20s_StopOutputs();
    return false;
  }
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)
  {
    g_motor_forward_20s_state = MOTOR_FORWARD_20S_INIT_FAULT;
    MotorForward20s_StopOutputs();
    return false;
  }
  if (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK)
  {
    g_motor_forward_20s_state = MOTOR_FORWARD_20S_INIT_FAULT;
    MotorForward20s_StopOutputs();
    return false;
  }

  /* 记录M3当前A/B相作为解码起点，清除遗留中断后才允许累计。 */
  s_m3_encoder_ready = false;
  s_previous_m3_ab_state = MotorForward20s_ReadM3EncoderState();
  __HAL_GPIO_EXTI_CLEAR_IT(ENC3_A_Pin | ENC3_B_Pin);
  g_motor_forward_20s_m3_encoder_total = 0;
  g_motor_forward_20s_m4_encoder_total = 0;
  g_motor_forward_20s_m3_invalid_transitions = 0U;
  s_m3_encoder_ready = true;

  /* 保存M4硬件计数器起始值，避免第一次采样产生虚假大增量。 */
  s_previous_m4_encoder = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  s_encoder_sample_ms = now;
  s_start_button.sampled =
      HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  s_start_button.stable = s_start_button.sampled;
  s_start_button.changed_ms = now;
  return true;
}

/**
 * @brief  电机调试主任务，必须在while(1)中持续调用。
 * @note   处理顺序为：更新编码器、检查安全按钮、检查停转、处理超时、处理PB3。
 */
void MotorForward20s_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;
  uint32_t limit;
  uint32_t m3_no_motion_ms;
  uint32_t m4_no_motion_ms;
  bool start_edge;
  bool m3_stopped;
  bool m4_stopped;
  bool m3_direction_ok;
  bool m4_direction_ok;
  MotorForward20sAbortReason safety_reason;

  /* 1. 先更新编码器，确保后面的停转与方向判断使用最新数据。 */
  MotorForward20s_UpdateEncoders(now);
  MotorForward20s_ObserveMotion(now);
  /* 2. 读取经过消抖的PB3“新按下”事件。 */
  start_edge = MotorForward20s_StartPressedEdge(now);

  /* 3. PB4/PB5安全停车优先级最高，不受当前状态限制。 */
  safety_reason = MotorForward20s_GetSafetyButtonReason();
  if (safety_reason != MOTOR_FORWARD_20S_ABORT_NONE)
  {
    MotorForward20s_Abort(safety_reason);
    return;
  }

  if (MotorForward20s_IsActive())
  {
    /* 运行过程中PB3再次产生有效按下沿，也会锁止停车。 */
    if (start_edge)
    {
      MotorForward20s_Abort(MOTOR_FORWARD_20S_ABORT_START_REPRESS);
      return;
    }

    elapsed = (uint32_t)(now - s_run_started_ms);
    g_motor_forward_20s_elapsed_ms = elapsed;

    /*
     * 启动后的前500 ms给电机留出起转时间；之后只要任一路编码器
     * 连续500 ms没有有效变化，就认为可能停转、断线或严重卡滞并停车。
     */
    m3_no_motion_ms = (uint32_t)(now - s_m3_last_motion_ms);
    m4_no_motion_ms = (uint32_t)(now - s_m4_last_motion_ms);

    m3_stopped = false;
    m4_stopped = false;

    if (m3_no_motion_ms >= MOTOR_FORWARD_20S_STALL_TIMEOUT_MS)
    {
      m3_stopped = true;
    }
    if (m4_no_motion_ms >= MOTOR_FORWARD_20S_STALL_TIMEOUT_MS)
    {
      m4_stopped = true;
    }

    if (elapsed >= MOTOR_FORWARD_20S_STALL_TIMEOUT_MS)
    {
      if (m3_stopped || m4_stopped)
      {
        MotorForward20s_FinishMotion(MOTOR_FORWARD_20S_STALL_FAULT,
                                     elapsed);
        return;
      }
    }

    /* 低速检查运行1秒，全PWM阶段运行5秒。 */
    if (g_motor_forward_20s_state == MOTOR_FORWARD_20S_CHECK_RUNNING)
    {
      limit = MOTOR_FORWARD_20S_CHECK_TIME_MS;
    }
    else
    {
      limit = MOTOR_FORWARD_20S_RUN_TIME_MS;
    }

    if (elapsed >= limit)
    {
      if (g_motor_forward_20s_state == MOTOR_FORWARD_20S_CHECK_RUNNING)
      {
        /* 先停车并保存增量，然后再检查两路编码器方向符号。 */
        MotorForward20s_FinishMotion(MOTOR_FORWARD_20S_WAITING_CONFIRM,
                                     MOTOR_FORWARD_20S_CHECK_TIME_MS);

        m3_direction_ok = MotorForward20s_DirectionMatches(
            g_motor_forward_20s_last_m3_delta,
            MOTOR_FORWARD_20S_M3_DIRECTION);
        m4_direction_ok = MotorForward20s_DirectionMatches(
            g_motor_forward_20s_last_m4_delta,
            MOTOR_FORWARD_20S_M4_DIRECTION);

        if (!m3_direction_ok)
        {
          /* M3方向不符，禁止进入全PWM阶段。 */
          g_motor_forward_20s_state = MOTOR_FORWARD_20S_DIRECTION_FAULT;
        }
        else if (!m4_direction_ok)
        {
          /* M4方向不符，禁止进入全PWM阶段。 */
          g_motor_forward_20s_state = MOTOR_FORWARD_20S_DIRECTION_FAULT;
        }
      }
      else
      {
        /* 全PWM达到5秒后自动停车并进入完成状态。 */
        MotorForward20s_FinishMotion(MOTOR_FORWARD_20S_COMPLETE,
                                     MOTOR_FORWARD_20S_RUN_TIME_MS);
      }
    }
    return;
  }

  if (g_motor_forward_20s_state == MOTOR_FORWARD_20S_WAITING_CHECK)
  {
    if (start_edge)
    {
      /* 第一次PB3只启动低PWM方向检查。 */
      MotorForward20s_StartMotion(MOTOR_FORWARD_20S_CHECK_RUNNING, now);
    }
    return;
  }

  if (g_motor_forward_20s_state == MOTOR_FORWARD_20S_WAITING_CONFIRM)
  {
    if (start_edge)
    {
      /* 只有方向检查通过后，第二次PB3才允许启动100% PWM。 */
      MotorForward20s_StartMotion(MOTOR_FORWARD_20S_RUNNING, now);
    }
  }
}
