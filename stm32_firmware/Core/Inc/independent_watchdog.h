#ifndef INDEPENDENT_WATCHDOG_H
#define INDEPENDENT_WATCHDOG_H

#include <stdbool.h>

/* 标称LSI=32kHz、预分频64、重装999，标称约2s；实值受LSI容差影响。 */
bool IndependentWatchdog_Start(void);
void IndependentWatchdog_Refresh(void);

#endif
