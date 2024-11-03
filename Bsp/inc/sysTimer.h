#ifndef _SYSTIMER_H
#define _SYSTIMER_H

#include "main.h"
#include "tim.h"

#define SYS_TIMER_ROUND_TICK 1e6f
#define SYS_TIMER_TICK_TIME 1e-6f


void sysTimer_Start(void);
float sysTimer_getTimeS(void);
void sysTimer_Callback(void);
uint64_t sysTimer_getTimeUs(void);



#endif
