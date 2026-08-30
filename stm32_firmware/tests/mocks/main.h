/*
 * 电脑端测试使用的 CubeMX main.h 引脚替身。
 * 引脚名称与正式 main.h 保持一致，端口指向测试中的虚拟 GPIO 对象。
 */

#ifndef MAIN_H
#define MAIN_H

#include "stm32f4xx_hal.h"

extern GPIO_TypeDef mock_gpio_a;
extern GPIO_TypeDef mock_gpio_b;
extern GPIO_TypeDef mock_gpio_c;

#define M1_PWM_Pin         GPIO_PIN_0
#define M1_PWM_GPIO_Port   (&mock_gpio_a)
#define M1_IN1_Pin         GPIO_PIN_1
#define M1_IN1_GPIO_Port   (&mock_gpio_a)
#define M1_IN2_Pin         GPIO_PIN_2
#define M1_IN2_GPIO_Port   (&mock_gpio_a)
#define M2_IN1_Pin         GPIO_PIN_3
#define M2_IN1_GPIO_Port   (&mock_gpio_a)
#define M2_IN2_Pin         GPIO_PIN_4
#define M2_IN2_GPIO_Port   (&mock_gpio_a)
#define M2_PWM_Pin         GPIO_PIN_5
#define M2_PWM_GPIO_Port   (&mock_gpio_a)
#define M3_IN1_Pin         GPIO_PIN_7
#define M3_IN1_GPIO_Port   (&mock_gpio_a)
#define M3_IN2_Pin         GPIO_PIN_4
#define M3_IN2_GPIO_Port   (&mock_gpio_c)
#define M4_IN1_Pin         GPIO_PIN_5
#define M4_IN1_GPIO_Port   (&mock_gpio_c)
#define M4_IN2_Pin         GPIO_PIN_0
#define M4_IN2_GPIO_Port   (&mock_gpio_b)
#define IMU_CS_Pin         GPIO_PIN_2
#define IMU_CS_GPIO_Port   (&mock_gpio_b)
#define ENC3_A_Pin         GPIO_PIN_8
#define ENC3_A_GPIO_Port   (&mock_gpio_c)
#define ENC3_B_Pin         GPIO_PIN_9
#define ENC3_B_GPIO_Port   (&mock_gpio_c)
#define ENC1_A_Pin         GPIO_PIN_14
#define ENC1_A_GPIO_Port   (&mock_gpio_b)
#define ENC1_B_Pin         GPIO_PIN_15
#define ENC1_B_GPIO_Port   (&mock_gpio_b)

#define KEY_START_Pin       GPIO_PIN_3
#define KEY_START_GPIO_Port (&mock_gpio_b)
#define KEY_RED_Pin         GPIO_PIN_4
#define KEY_RED_GPIO_Port   (&mock_gpio_b)
#define KEY_BLUE_Pin        GPIO_PIN_5
#define KEY_BLUE_GPIO_Port  (&mock_gpio_b)

#define SERVO_1_Pin          GPIO_PIN_0
#define SERVO_1_GPIO_Port    (&mock_gpio_c)
#define SERVO_2_Pin          GPIO_PIN_1
#define SERVO_2_GPIO_Port    (&mock_gpio_c)
#define BUZZER_Pin           GPIO_PIN_10
#define BUZZER_GPIO_Port     (&mock_gpio_a)

#endif /* MAIN_H */
