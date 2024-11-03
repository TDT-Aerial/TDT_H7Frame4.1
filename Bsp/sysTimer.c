#include "sysTimer.h"

uint64_t timerRound = 0;

void sysTimer_Start(void)
{
	//HAL_TIM_Base_Start(&htim24);
	HAL_TIM_Base_Start_IT(&htim24);
}

float sysTimer_getTimeS(void)
{
	return ((float)timerRound * SYS_TIMER_ROUND_TICK + (float)htim24.Instance->CNT) * SYS_TIMER_TICK_TIME;
}

uint64_t sysTimer_getTimeUs(void)
{
	return ((float)timerRound * SYS_TIMER_ROUND_TICK + (float)htim24.Instance->CNT);
}

void sysTimer_Callback(void)
{
	timerRound++;
}