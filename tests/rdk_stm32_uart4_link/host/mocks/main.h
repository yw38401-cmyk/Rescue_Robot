#ifndef UART_LINK_TEST_MOCK_MAIN_H
#define UART_LINK_TEST_MOCK_MAIN_H

#include <stdint.h>

typedef enum
{
  HAL_OK = 0,
  HAL_ERROR = 1
} HAL_StatusTypeDef;

typedef struct
{
  void *Instance;
} UART_HandleTypeDef;

extern uint8_t mock_uart4_instance;

#define UART4 ((void *)&mock_uart4_instance)

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart,
                                     uint8_t *data,
                                     uint16_t length);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,
                                      uint8_t *data,
                                      uint16_t length);

#endif /* UART_LINK_TEST_MOCK_MAIN_H */
