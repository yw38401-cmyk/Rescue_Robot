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
  HAL_ERROR = 1
} HAL_StatusTypeDef;

typedef struct
{
  void *Instance;
  uint32_t compare_ch1;
  uint32_t compare_ch4;
  uint32_t counter;
} TIM_HandleTypeDef;

typedef struct
{
  void *Instance;
} I2C_HandleTypeDef;

typedef struct
{
  void *Instance;
} UART_HandleTypeDef;

typedef struct
{
  void *Instance;
} ADC_HandleTypeDef;

extern uint32_t mock_i2c1_instance;
extern uint32_t mock_uart4_instance;

#define I2C1  ((void *)&mock_i2c1_instance)
#define UART4 ((void *)&mock_uart4_instance)
extern uint32_t mock_adc1_instance;
#define ADC1 ((void *)&mock_adc1_instance)
#define I2C_MEMADD_SIZE_8BIT 1U

#define GPIO_PIN_0   ((uint16_t)0x0001U)
#define GPIO_PIN_1   ((uint16_t)0x0002U)
#define GPIO_PIN_2   ((uint16_t)0x0004U)
#define GPIO_PIN_3   ((uint16_t)0x0008U)
#define GPIO_PIN_4   ((uint16_t)0x0010U)
#define GPIO_PIN_5   ((uint16_t)0x0020U)
#define GPIO_PIN_7   ((uint16_t)0x0080U)
#define GPIO_PIN_8   ((uint16_t)0x0100U)
#define GPIO_PIN_9   ((uint16_t)0x0200U)
#define GPIO_PIN_10  ((uint16_t)0x0400U)
#define GPIO_PIN_14  ((uint16_t)0x4000U)
#define GPIO_PIN_15  ((uint16_t)0x8000U)

#define TIM_CHANNEL_1 1U
#define TIM_CHANNEL_4 4U
#define TIM_CHANNEL_ALL 0xFFFFU

extern uint32_t mock_tim1_instance;
extern uint32_t mock_tim2_instance;
extern uint32_t mock_tim3_instance;
extern uint32_t mock_tim5_instance;
extern uint32_t mock_tim8_instance;
extern uint32_t mock_tim6_instance;
#define TIM1 ((void *)&mock_tim1_instance)
#define TIM2 ((void *)&mock_tim2_instance)
#define TIM3 ((void *)&mock_tim3_instance)
#define TIM5 ((void *)&mock_tim5_instance)
#define TIM8 ((void *)&mock_tim8_instance)
#define TIM6 ((void *)&mock_tim6_instance)

uint32_t HAL_GetTick(void);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
void HAL_GPIO_WritePin(GPIO_TypeDef *port,
                       uint16_t pin,
                       GPIO_PinState state);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *i2c,
                                   uint16_t device_address,
                                   uint16_t memory_address,
                                   uint16_t memory_address_size,
                                   uint8_t *data,
                                   uint16_t length,
                                   uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *i2c,
                                    uint16_t device_address,
                                    uint16_t memory_address,
                                    uint16_t memory_address_size,
                                    uint8_t *data,
                                    uint16_t length,
                                    uint32_t timeout);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,
                                      uint8_t *data,
                                      uint16_t length);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart,
                                     uint8_t *data,
                                     uint16_t length);
uint32_t HAL_GetUIDw0(void);
uint32_t HAL_GetUIDw1(void);
uint32_t HAL_GetUIDw2(void);
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *adc);
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *adc,
                                            uint32_t timeout);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *adc);
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *adc);
void MockHal_SetCompare(TIM_HandleTypeDef *timer,
                        uint32_t channel,
                        uint32_t value);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer,
                                    uint32_t channel);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer,
                                        uint32_t channel);
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *timer);
HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *timer);

#define __HAL_TIM_SET_COMPARE(timer, channel, value) \
  MockHal_SetCompare((timer), (channel), (value))
#define __HAL_TIM_SET_COUNTER(timer, value) ((timer)->counter = (value))
#define __HAL_TIM_SET_AUTORELOAD(timer, value) ((void)(timer), (void)(value))
#define __HAL_TIM_GET_COUNTER(timer) ((timer)->counter)
#define __HAL_GPIO_EXTI_CLEAR_IT(pins) ((void)(pins))

extern uint32_t mock_primask;
#define __get_PRIMASK() (mock_primask)
#define __disable_irq() (mock_primask = 1U)
#define __set_PRIMASK(value) (mock_primask = (value))

#endif /* STM32F4XX_HAL_H */
