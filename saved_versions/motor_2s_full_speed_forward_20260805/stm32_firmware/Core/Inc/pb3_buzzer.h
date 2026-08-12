#ifndef PB3_BUZZER_H
#define PB3_BUZZER_H

#include "main.h"

#include <stdbool.h>

/* PB3稳定30 ms后认定为一次有效按下。 */
#define PB3_BUZZER_DEBOUNCE_MS   30U
/* 每次有效按下后，PA10蜂鸣器响300 ms。 */
#define PB3_BUZZER_ON_TIME_MS   300U

/* true表示蜂鸣器当前为高电平发声状态。 */
extern volatile bool g_pb3_buzzer_active;

void Pb3Buzzer_Init(void);
void Pb3Buzzer_Task(void);
void Pb3Buzzer_Stop(void);

#endif /* PB3_BUZZER_H */
