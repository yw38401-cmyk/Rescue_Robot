/*
 * 电脑端 robot_app 测试使用的最小 HAL 替身。
 * 只声明被正式应用实际调用的类型、常量和函数，不模拟完整 STM32 HAL。
 */

#ifndef STM32F4XX_HAL_H
#define STM32F4XX_HAL_H

#include <stdint.h>

typedef struct
{
  uint32_t id;
  uint32_t IDR;
} GPIO_TypeDef;

extern GPIO_TypeDef mock_gpio_a;
extern GPIO_TypeDef mock_gpio_b;
extern GPIO_TypeDef mock_gpio_c;

#define GPIOA (&mock_gpio_a)
#define GPIOB (&mock_gpio_b)
#define GPIOC (&mock_gpio_c)

typedef enum
{
  GPIO_PIN_RESET = 0,
  GPIO_PIN_SET
} GPIO_PinState;

typedef enum
{
  HAL_OK = 0,
  HAL_ERROR = 1,
  HAL_BUSY = 2,
  HAL_TIMEOUT = 3
} HAL_StatusTypeDef;

typedef struct
{
  void *Instance;
} ADC_HandleTypeDef;

typedef struct
{
  void *Instance;
} UART_HandleTypeDef;

typedef struct
{
  void *Instance;
  uint32_t compare_ch1;
  uint32_t compare_ch4;
  uint16_t counter;
} TIM_HandleTypeDef;

#define TIM1 ((void *)1)
#define TIM3 ((void *)3)
#define ADC1 ((void *)11)
#define UART4 ((void *)14)

#define GPIO_PIN_0   ((uint16_t)0x0001U)
#define GPIO_PIN_1   ((uint16_t)0x0002U)
#define GPIO_PIN_3   ((uint16_t)0x0008U)
#define GPIO_PIN_4   ((uint16_t)0x0010U)
#define GPIO_PIN_5   ((uint16_t)0x0020U)
#define GPIO_PIN_7   ((uint16_t)0x0080U)
#define GPIO_PIN_8   ((uint16_t)0x0100U)
#define GPIO_PIN_9   ((uint16_t)0x0200U)
#define GPIO_PIN_10  ((uint16_t)0x0400U)

#define TIM_CHANNEL_1 1U
#define TIM_CHANNEL_4 4U
#define TIM_CHANNEL_ALL 0xFFFFU

uint32_t HAL_GetTick(void);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
void HAL_GPIO_WritePin(GPIO_TypeDef *port,
                       uint16_t pin,
                       GPIO_PinState state);
void MockHal_SetCompare(TIM_HandleTypeDef *timer,
                        uint32_t channel,
                        uint32_t value);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer,
                                    uint32_t channel);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer,
                                        uint32_t channel);
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *adc);
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *adc,
                                            uint32_t timeout);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *adc);
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *adc);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart,
                                    const uint8_t *data,
                                    uint16_t length,
                                    uint32_t timeout);

#define __HAL_TIM_SET_COMPARE(timer, channel, value) \
  MockHal_SetCompare((timer), (channel), (value))
#define __HAL_TIM_GET_COUNTER(timer) ((timer)->counter)
#define __HAL_GPIO_EXTI_CLEAR_IT(pins) ((void)(pins))

#endif /* STM32F4XX_HAL_H */
