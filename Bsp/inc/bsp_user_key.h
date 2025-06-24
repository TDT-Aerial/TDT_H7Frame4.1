#ifndef __BSP_USER_KEY_H__
#define __BSP_USER_KEY_H__

#include "gpio.h"

#define BUTTON_NOT_PRESSED      0
#define BUTTON_PRESSED          1

typedef enum
{
    N_KEY,
	P_TICK_KEY,
	P_KEY,
	N_TICK_KEY
}KeyState;
extern KeyState keyState;
int8_t BSP_UserKey_Detect(void);
#endif
