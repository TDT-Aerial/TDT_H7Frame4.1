#include "PWM_Items.h"

//#define PWM_CH1 TIM1->CCR3 PE13
//#define PWM_CH2 TIM1->CCR1 PE9
//#define PWM_CH3 TIM2->CCR3 PA2
//#define PWM_CH4 TIM2->CCR1 PA0
In_Item* In_Item::in_list[4];
uint8_t In_Item::in_num = 0;

void In_Item::init()
{
	for (uint8_t i = 0; i < In_Item::in_num;i++)
	{
		GPIO_InitTypeDef GPIO_InitStruct = {0};
		switch (In_Item::in_list[i]->mod)
		{
		case in_pull_up:
			GPIO_InitStruct.Pull = GPIO_PULLUP;
			break;
		case in_pull_dn:
			GPIO_InitStruct.Pull = GPIO_PULLDOWN;
			break;
		case in_float:
			GPIO_InitStruct.Pull = GPIO_NOPULL; 
			
		}
		switch (In_Item::in_list[i]->ch)
		{
		case 0:
			HAL_GPIO_DeInit(GPIOE, GPIO_PIN_13);
			GPIO_InitStruct.Pin = GPIO_PIN_13;
			GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
			HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
			break;
		case 1:
			HAL_GPIO_DeInit(GPIOE, GPIO_PIN_9);
			GPIO_InitStruct.Pin = GPIO_PIN_9;
			GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
			HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
			break;
		case 2:
			HAL_GPIO_DeInit(GPIOA, GPIO_PIN_2);
			GPIO_InitStruct.Pin = GPIO_PIN_2;
			GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
			HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
			break;
		case 3:
			HAL_GPIO_DeInit(GPIOA, GPIO_PIN_0);
			GPIO_InitStruct.Pin = GPIO_PIN_0;
			GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
			HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
			break;
				
		}
	}
}

uint8_t In_Item::value()
{
	
	switch (ch)
	{
	case 0:
		val = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_13);
		break;
	case 1:
		val = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_9);
		break;
	case 2:
		val = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2);
		break;
	case 3:
		val = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);
		break;
			
	}
	return val;
}

PWM_Item* PWM_Item::pwm_items_list[4] = {NULL,NULL,NULL,NULL};
uint8_t PWM_Item::pwm_items_num = 0;
uint8_t PWM_Item::pwm_init_ok = 0;
void PWM_Item::pwm_start()
{
	
//	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
//	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
//	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
//	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
	for (uint8_t i = 0; i < PWM_Item::pwm_items_num; i++)
	{
		switch (PWM_Item::pwm_items_list[i]->channel)
		{
			case 0:
				HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
				break;
			case 1:
				HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
				break;
			case 2:
				HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
				break;
			case 3:
				HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
				break;
			default:
				break;
		}
	}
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