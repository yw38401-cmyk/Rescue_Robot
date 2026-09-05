#ifndef STRAIGHT_FORWARD_3S_TEST_H
#define STRAIGHT_FORWARD_3S_TEST_H

#include <stdbool.h>

/* 独立测试入口：PB3有效按下后四轮同向前进3000 ms。 */
bool StraightForward3s_Init(void);
void StraightForward3s_Task(void);
void StraightForward3s_EmergencyStop(void);

#endif
