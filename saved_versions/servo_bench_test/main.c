#include "stm32f4xx_hal.h"

/*
 * 独立舵机台架测试
 *
 * 默认信号输出：PC0
 * 如需测试 PC1，只把 SERVO_SIGNAL_PIN 改成 GPIO_PIN_1。
 *
 * TODO: 1300~1700 us 只是保守台架范围，不是最终机械安全范围。
 * 首次测试必须脱开连杆，并使用独立限流电源/BEC。
 */
#define SERVO_GPIO_PORT                 GPIOC
#define SERVO_SIGNAL_PIN                GPIO_PIN_0
#define SERVO_ALL_PINS                  (GPIO_PIN_0 | GPIO_PIN_1)

#define SERVO_TIMER_TICK_US             10U
#define SERVO_FRAME_US                  20000U
#define SERVO_FRAME_TICKS               (SERVO_FRAME_US / SERVO_TIMER_TICK_US)

#define SERVO_CENTER_US                 1500U
#define SERVO_TEST_MIN_US               1300U
#define SERVO_TEST_MAX_US               1700U
#define SERVO_STEP_US                   10U
#define SERVO_STEP_INTERVAL_MS          50U
#define SERVO_START_DELAY_MS            2000U

#if ((SERVO_FRAME_US % SERVO_TIMER_TICK_US) != 0U)
#error "SERVO_FRAME_US must be divisible by SERVO_TIMER_TICK_US"
#endif

#if ((SERVO_TEST_MIN_US >= SERVO_TEST_MAX_US) || \
     (SERVO_TEST_MAX_US >= SERVO_FRAME_US))
#error "Invalid servo pulse range"
#endif

static TIM_HandleTypeDef s_tim5;
static volatile uint16_t s_frame_tick;
static volatile uint16_t s_pulse_ticks;
static volatile uint8_t s_servo_enabled;

static void SystemClock_Config(void);
static void Servo_GPIO_Init(void);
static HAL_StatusTypeDef Servo_TIM5_Init(void);
static HAL_StatusTypeDef Servo_Start(void);
static void Servo_Stop(void);
static void Servo_TestTask(void);
static void Error_Handler(void);

static void Servo_OutputHigh(void)
{
  SERVO_GPIO_PORT->BSRR = (uint32_t)SERVO_SIGNAL_PIN;
}

static void Servo_OutputLow(void)
{
  SERVO_GPIO_PORT->BSRR = ((uint32_t)SERVO_ALL_PINS << 16U);
}

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  Servo_GPIO_Init();

  if ((Servo_TIM5_Init() != HAL_OK) || (Servo_Start() != HAL_OK))
  {
    Error_Handler();
  }

  while (1)
  {
    Servo_TestTask();
  }
}

static void SystemClock_Config(void)
{
  RCC_OscInitTypeDef oscillator = {0};
  RCC_ClkInitTypeDef clocks = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  oscillator.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  oscillator.HSEState = RCC_HSE_ON;
  oscillator.PLL.PLLState = RCC_PLL_ON;
  oscillator.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  oscillator.PLL.PLLM = 8U;
  oscillator.PLL.PLLN = 336U;
  oscillator.PLL.PLLP = RCC_PLLP_DIV2;
  oscillator.PLL.PLLQ = 4U;
  if (HAL_RCC_OscConfig(&oscillator) != HAL_OK)
  {
    Error_Handler();
  }

  clocks.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                     RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clocks.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clocks.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clocks.APB1CLKDivider = RCC_HCLK_DIV4;
  clocks.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

static void Servo_GPIO_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  Servo_OutputLow();

  gpio.Pin = SERVO_ALL_PINS;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SERVO_GPIO_PORT, &gpio);
}

static HAL_StatusTypeDef Servo_TIM5_Init(void)
{
  __HAL_RCC_TIM5_CLK_ENABLE();

  /*
   * APB1 timer clock = 84 MHz.
   * 84 MHz / (83 + 1) = 1 MHz; (9 + 1) ticks = 10 us/update.
   */
  s_tim5.Instance = TIM5;
  s_tim5.Init.Prescaler = 83U;
  s_tim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  s_tim5.Init.Period = 9U;
  s_tim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  s_tim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_Base_Init(&s_tim5) != HAL_OK)
  {
    return HAL_ERROR;
  }

  HAL_NVIC_SetPriority(TIM5_IRQn, 10U, 0U);
  HAL_NVIC_EnableIRQ(TIM5_IRQn);
  return HAL_OK;
}

static HAL_StatusTypeDef Servo_Start(void)
{
  s_frame_tick = 0U;
  s_pulse_ticks = SERVO_CENTER_US / SERVO_TIMER_TICK_US;
  s_servo_enabled = 1U;

  if (HAL_TIM_Base_Start_IT(&s_tim5) != HAL_OK)
  {
    s_servo_enabled = 0U;
    Servo_OutputLow();
    return HAL_ERROR;
  }

  return HAL_OK;
}

static void Servo_Stop(void)
{
  s_servo_enabled = 0U;
  if (s_tim5.Instance == TIM5)
  {
    (void)HAL_TIM_Base_Stop_IT(&s_tim5);
  }
  Servo_OutputLow();
}

static void Servo_TestTask(void)
{
  static uint32_t start_ms;
  static uint32_t last_step_ms;
  static int8_t direction = 1;
  uint32_t now_ms = HAL_GetTick();
  uint16_t pulse_us;

  if (start_ms == 0U)
  {
    start_ms = now_ms;
    last_step_ms = now_ms;
  }

  if (((uint32_t)(now_ms - start_ms) < SERVO_START_DELAY_MS) ||
      ((uint32_t)(now_ms - last_step_ms) < SERVO_STEP_INTERVAL_MS))
  {
    return;
  }

  last_step_ms = now_ms;
  pulse_us = (uint16_t)(s_pulse_ticks * SERVO_TIMER_TICK_US);

  if (direction > 0)
  {
    if (pulse_us < SERVO_TEST_MAX_US)
    {
      pulse_us += SERVO_STEP_US;
    }
    else
    {
      direction = -1;
      pulse_us -= SERVO_STEP_US;
    }
  }
  else
  {
    if (pulse_us > SERVO_TEST_MIN_US)
    {
      pulse_us -= SERVO_STEP_US;
    }
    else
    {
      direction = 1;
      pulse_us += SERVO_STEP_US;
    }
  }

  s_pulse_ticks = pulse_us / SERVO_TIMER_TICK_US;
}

void SysTick_Handler(void)
{
  HAL_IncTick();
}

void TIM5_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&s_tim5);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
  if (timer->Instance != TIM5)
  {
    return;
  }

  if (s_servo_enabled == 0U)
  {
    s_frame_tick = 0U;
    Servo_OutputLow();
    return;
  }

  if (s_frame_tick == 0U)
  {
    Servo_OutputHigh();
  }

  s_frame_tick++;

  if (s_frame_tick >= s_pulse_ticks)
  {
    SERVO_GPIO_PORT->BSRR = ((uint32_t)SERVO_SIGNAL_PIN << 16U);
  }

  if (s_frame_tick >= SERVO_FRAME_TICKS)
  {
    s_frame_tick = 0U;
  }
}

static void Error_Handler(void)
{
  Servo_Stop();
  __disable_irq();
  while (1)
  {
  }
}
