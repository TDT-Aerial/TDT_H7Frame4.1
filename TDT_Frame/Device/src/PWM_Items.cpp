#include "PWM_Items.h"

PWM_Item* PWM_Item::pwm_items_list[4] = {NULL,NULL,NULL,NULL};
uint8_t PWM_Item::pwm_items_num = 0;
uint8_t PWM_Item::pwm_init_ok = 0;
void PWM_Item::pwm_start()
{
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
//	for (uint8_t i = 0; i < PWM_Item::pwm_items_num; i++)
//	{
//		switch (PWM_Item::pwm_items_list[i]->channel)
//		{
//			case 0:
//				HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
//				break;
//			case 1:
//				HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
//				break;
//			case 2:
//				HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
//				break;
//			case 3:
//				HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
//				break;
//			default:
//				break;
//		}
//	}
}

void PWM_Item::pwm_update()
{
	if (PWM_Item::pwm_init_ok)
	{
		for (uint8_t i = 0; i < PWM_Item::pwm_items_num; i++)
		{
			if (H7_ctrBoard.deforceFlag)
			{
				//PW_5V_OFF;
				switch (PWM_Item::pwm_items_list[i]->channel)
				{
					case 0:
						PWM_CH1 = PWM_Item::pwm_items_list[i]->deforceCCR;
						break;
					case 1:
						PWM_CH2 = PWM_Item::pwm_items_list[i]->deforceCCR;
						break;
					case 2:
						PWM_CH3 = PWM_Item::pwm_items_list[i]->deforceCCR;
						break;
					case 3:
						PWM_CH4 = PWM_Item::pwm_items_list[i]->deforceCCR;
						break;
					default:
						break;
				}
			}
			else
			{
				//PW_5V_ON;
				switch (PWM_Item::pwm_items_list[i]->channel)
				{
					case 0:
						PWM_CH1 = PWM_Item::pwm_items_list[i]->ccr;
						break;
					case 1:
						PWM_CH2 = PWM_Item::pwm_items_list[i]->ccr;
						break;
					case 2:
						PWM_CH3 = PWM_Item::pwm_items_list[i]->ccr;
						break;
					case 3:
						PWM_CH4 = PWM_Item::pwm_items_list[i]->ccr;
						break;
					default:
						break;
				}
			}
		}
	}
	else
	{
		uint8_t tmp_ok = 1;
		for (uint8_t i = 0; i < PWM_Item::pwm_items_num; i++)
		{
			tmp_ok &= pwm_items_list[i]->init();
			switch (PWM_Item::pwm_items_list[i]->channel)
			{
				case 0:
					PWM_CH1 = PWM_Item::pwm_items_list[i]->ccr;
					break;
				case 1:
					PWM_CH2 = PWM_Item::pwm_items_list[i]->ccr;
					break;
				case 2:
					PWM_CH3 = PWM_Item::pwm_items_list[i]->ccr;
					break;
				case 3:
					PWM_CH4 = PWM_Item::pwm_items_list[i]->ccr;
					break;
				default:
					break;
			}
		}
		
		PWM_Item::pwm_init_ok = tmp_ok;
	}
}

uint8_t brushless_motor::init()
{
#if PWM_MOTOR_CALI == 0
	if (init_tim == 0)
	{
		init_tim = sysTimer_getTimeS();
	}
	if (sysTimer_getTimeS() - init_tim < PWM_INIT_TIM1)
	{
		this->ccr = RST_THR;
		return 0;
	}
	else if (sysTimer_getTimeS() - init_tim < PWM_INIT_TIM2)
	{
		this->ccr = LOW_THR;
		return 0;
	}
	else
	{
		return 1;
	}
#else
	if (init_tim == 0)
	{
		init_tim = sysTimer_getTimeS();
	}
	if (sysTimer_getTimeS() - init_tim < PWM_CALI_TIM1)
	{
		this->ccr = HIGH_THR;
		return 0;
	}
	else if (sysTimer_getTimeS() - init_tim < PWM_CALI_TIM2)
	{
		this->ccr = RST_THR;
		return 0;
	}
	else if (sysTimer_getTimeS() - init_tim < PWM_CALI_TIM3)
	{
		this->ccr = LOW_THR;
		return 0;
	}
	else
	{
		return 1;
	}
#endif
	
}