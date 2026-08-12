#ifndef PB3_BUZZER_H
#define PB3_BUZZER_H

#include "main.h"

#include <stdbool.h>

#define PB3_BUZZER_DEBOUNCE_MS   30U
#define PB3_BUZZER_ON_TIME_MS   300U

extern volatile bool g_pb3_buzzer_active;
extern volatile uint32_t g_pb3_buzzer_press_count;

void Pb3Buzzer_Init(void);
void Pb3Buzzer_Task(void);
void Pb3Buzzer_Stop(void);

#endif /* PB3_BUZZER_H */
