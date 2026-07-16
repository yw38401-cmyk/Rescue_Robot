#ifndef ROBOT_APP_H
#define ROBOT_APP_H

#include "stm32f4xx_hal.h"

HAL_StatusTypeDef RobotApp_Init(void);
void RobotApp_Task(void);

#endif
