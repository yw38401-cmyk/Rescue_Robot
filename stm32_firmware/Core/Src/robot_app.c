/**
  ******************************************************************************
  * @file    robot_app.c
  * @brief   正式 STM32 应用调度、按钮消抖和底盘安全门控实现。
  *
  * 当前整改阶段的执行顺序：
  * 1. RobotApp_Init() 先把 PWM 和方向输出归零；
  * 2. 初始化三个低有效按钮的消抖状态；
  * 3. RobotApp_Task() 在主循环中非阻塞地更新按钮；
  * 4. robot_start_gate 模块执行阵营选择和启动规则；
  * 5. 底盘三环已经迁入，但UART4看门狗和低压保护完成前不发运动许可。
  *
  * 本文件不在中断中延时、打印日志或执行阻塞式串口收发。
  ******************************************************************************
  */

#include "robot_app.h"

#include "app_config.h"
#include "chassis_controller.h"

/** 单个低有效按钮的非阻塞消抖状态。 */
typedef struct
{
  /** GPIO 端口和引脚来自 app_config.h 的已确认映射。 */
  GPIO_TypeDef *port;
  uint16_t pin;
  /** 最近一次直接采样值，可能仍包含机械抖动。 */
  GPIO_PinState sampled_state;
  /** 连续稳定达到消抖时间后才更新的可信状态。 */
  GPIO_PinState stable_state;
  /** sampled_state 最近一次变化的 HAL 毫秒节拍。 */
  uint32_t sample_changed_ms;
  /** 稳定状态刚从松开变为按下时，仅置位一个任务周期。 */
  bool pressed_edge;
} DebouncedButton;

/* 三个按钮分别维护状态，避免长按或抖动造成重复事件。 */
static DebouncedButton start_button;
static DebouncedButton red_button;
static DebouncedButton blue_button;

/* 启动规则状态由纯逻辑模块集中管理，便于单元测试。 */
static RobotStartGate start_gate;

/**
  * @brief 将 M1～M4 的 PWM 和八个方向引脚全部恢复为安全值。
  *
  * 先判断 TIM3 句柄是否已经初始化，保证 Error_Handler() 即使在外设
  * 初始化中途被调用，也不会通过空定时器句柄访问寄存器。
  */
static void MotorOutputs_Stop(void)
{
  if (APP_MOTOR_PWM_TIMER.Instance != NULL)
  {
    /* M3左前和M4右前的两个硬件PWM通道均清零。 */
    __HAL_TIM_SET_COMPARE(&APP_MOTOR_PWM_TIMER,
                          APP_MOTOR_M3_PWM_CHANNEL,
                          0U);
    __HAL_TIM_SET_COMPARE(&APP_MOTOR_PWM_TIMER,
                          APP_MOTOR_M4_PWM_CHANNEL,
                          0U);
  }

  if (APP_MOTOR_M1_PWM_TIMER.Instance != NULL)
  {
    __HAL_TIM_SET_COMPARE(&APP_MOTOR_M1_PWM_TIMER,
                          APP_MOTOR_M1_PWM_CHANNEL,
                          0U);
  }
  if (APP_MOTOR_M2_PWM_TIMER.Instance != NULL)
  {
    __HAL_TIM_SET_COMPARE(&APP_MOTOR_M2_PWM_TIMER,
                          APP_MOTOR_M2_PWM_CHANNEL,
                          0U);
  }

  /* 八个方向输入全部拉低，禁止任何电机遗留方向命令。 */
  HAL_GPIO_WritePin(APP_MOTOR_M1_IN1_GPIO_PORT,
                    APP_MOTOR_M1_IN1_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M1_IN2_GPIO_PORT,
                    APP_MOTOR_M1_IN2_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M2_IN1_GPIO_PORT,
                    APP_MOTOR_M2_IN1_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M2_IN2_GPIO_PORT,
                    APP_MOTOR_M2_IN2_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M3_IN1_GPIO_PORT,
                    APP_MOTOR_M3_IN1_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M3_IN2_GPIO_PORT,
                    APP_MOTOR_M3_IN2_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M4_IN1_GPIO_PORT,
                    APP_MOTOR_M4_IN1_PIN,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APP_MOTOR_M4_IN2_GPIO_PORT,
                    APP_MOTOR_M4_IN2_PIN,
                    GPIO_PIN_RESET);
}

/**
  * @brief 用当前物理电平初始化一个按钮，不制造虚假的上电按下沿。
  */
static void Button_Init(DebouncedButton *button,
                        GPIO_TypeDef *port,
                        uint16_t pin,
                        uint32_t now)
{
  GPIO_PinState state = HAL_GPIO_ReadPin(port, pin);

  /* 采样态和稳定态从同一物理电平开始，上电按住不会直接触发启动。 */
  button->port = port;
  button->pin = pin;
  button->sampled_state = state;
  button->stable_state = state;
  button->sample_changed_ms = now;
  button->pressed_edge = false;
}

/**
  * @brief 使用 HAL_GetTick() 时间差完成一次非阻塞按钮消抖。
  *
  * 原始电平每次变化都会重新计时；只有连续稳定达到
  * APP_BUTTON_DEBOUNCE_MS，才更新 stable_state。
  */
static void Button_Update(DebouncedButton *button, uint32_t now)
{
  GPIO_PinState sample = HAL_GPIO_ReadPin(button->port, button->pin);

  /* 按下沿只对当前一次 RobotApp_Task() 有效。 */
  button->pressed_edge = false;

  if (sample != button->sampled_state)
  {
    /* 发现新电平后重新开始稳定计时，不在这里立即接受按键。 */
    button->sampled_state = sample;
    button->sample_changed_ms = now;
  }

  /* 无符号时间差可正确处理 HAL 毫秒计数器回绕。 */
  if ((button->stable_state != button->sampled_state) &&
      ((uint32_t)(now - button->sample_changed_ms) >=
       APP_BUTTON_DEBOUNCE_MS))
  {
    button->stable_state = button->sampled_state;
    /* 按下接地，所以只有稳定低电平产生按下沿。 */
    button->pressed_edge = (button->stable_state == GPIO_PIN_RESET);
  }
}

/** @return true 表示消抖后的按钮当前处于低电平按下状态。 */
static bool Button_IsPressed(const DebouncedButton *button)
{
  return button->stable_state == GPIO_PIN_RESET;
}

HAL_StatusTypeDef RobotApp_Init(void)
{
  uint32_t now = HAL_GetTick();

  /* 任何按钮和状态初始化之前先停车，保证初始化失败也不产生运动。 */
  MotorOutputs_Stop();

  /* 清除旧阵营、旧确认、启动锁存和故障标志。 */
  RobotStartGate_Init(&start_gate);

  /* 读取三个按钮当前电平，初始化时不把“上电正按住”当作有效沿。 */
  Button_Init(&start_button,
              APP_KEY_START_GPIO_PORT,
              APP_KEY_START_PIN,
              now);
  Button_Init(&red_button,
              APP_KEY_RED_GPIO_PORT,
              APP_KEY_RED_PIN,
              now);
  Button_Init(&blue_button,
              APP_KEY_BLUE_GPIO_PORT,
              APP_KEY_BLUE_PIN,
              now);

  /* 只启动PWM/编码器硬件，比较值仍为0且运动许可默认为false。 */
  if (ChassisController_Init() != HAL_OK)
  {
    RobotStartGate_EnterFault(&start_gate);
    MotorOutputs_Stop();
    return HAL_ERROR;
  }
  return HAL_OK;
}

void RobotApp_Task(void)
{
  uint32_t now = HAL_GetTick();
  bool red_pressed;
  bool blue_pressed;

  /* 每轮主循环只做快速 GPIO 采样和时间判断，不阻塞主循环。 */
  Button_Update(&start_button, now);
  Button_Update(&red_button, now);
  Button_Update(&blue_button, now);

  /*
   * 三环模块已迁入，但正式UART4指令看门狗与低压阈值还没验证。
   * 当前始终撤销运动许可；这不会阻止编码器初始化，也不会产生PWM。
   */
  ChassisController_SetSafetyPermit(false);
  ChassisController_Task();

  /* 规则层只接收消抖后的稳定电平和单周期按下沿。 */
  red_pressed = Button_IsPressed(&red_button);
  blue_pressed = Button_IsPressed(&blue_button);

  /* 先处理阵营选择，再判断同一轮的启动按下沿。 */
  RobotStartGate_UpdateAlliance(&start_gate,
                                red_pressed,
                                blue_pressed,
                                red_button.pressed_edge,
                                blue_button.pressed_edge);
  RobotStartGate_TryStart(&start_gate,
                          start_button.pressed_edge,
                          red_pressed,
                          blue_pressed);
}

void RobotApp_EmergencyStop(void)
{
  /* 先锁死规则状态，再清除物理输出，防止后续任务重新启动车辆。 */
  RobotStartGate_EnterFault(&start_gate);
  ChassisController_EmergencyStop();
  MotorOutputs_Stop();
}

void RobotApp_SetRdkAllianceConfirmation(RobotAlliance alliance, bool confirmed)
{
  /* 协议层只提交已经完成帧校验和语义检查的结果。 */
  RobotStartGate_SetRdkConfirmation(&start_gate, alliance, confirmed);
}

RobotAlliance RobotApp_GetAlliance(void)
{
  /* 只读查询，不修改启动门控。 */
  return start_gate.alliance;
}

bool RobotApp_IsStartLatched(void)
{
  /* 只表示启动条件已被接受，不表示当前阶段已经开放电机输出。 */
  return start_gate.start_latched;
}

bool RobotApp_IsFaulted(void)
{
  /* 故障状态只能通过系统安全复位重新初始化。 */
  return start_gate.faulted;
}
