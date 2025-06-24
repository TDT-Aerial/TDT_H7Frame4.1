#include "bsp_user_key.h"

KeyState keyState = N_KEY;
uint32_t overTick = 0;

int8_t BSP_UserKey_Detect(void)
{
    GPIO_PinState pinSta;
    uint32_t nowTick = HAL_GetTick();
    pinSta = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15);
    
	static uint8_t last_pin_sta = 0;
	keyState = pinSta?P_KEY:N_KEY;
	if (last_pin_sta == 0 && pinSta == 1)
	{
		keyState = P_TICK_KEY;
	}
	
	if (last_pin_sta == 1 && pinSta == 0)
	{
		keyState = N_TICK_KEY;
	}
	last_pin_sta = pinSta;
	return pinSta;
}




