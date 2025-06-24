#ifndef _ON_BOARD_POWER_H
#define _ON_BOARD_POWER_H

#include "main.h"
#include "adc.h"
//#include "gpio.h"
#define PW_5V(x) HAL_GPIO_WritePin(GPIOC, POWER_5V_Pin, x);
#define PW_24V_1(x) HAL_GPIO_WritePin(GPIOC, POWER_24V_1_Pin, x);
#define PW_24V_2(x) HAL_GPIO_WritePin(GPIOC, POWER_24V_2_Pin, x);


#define PW_5V_ON PW_5V(1)
#define PW_5V_OFF PW_5V(0)
#define PW_24V_1_ON PW_24V_1(1)
#define PW_24V_2_ON PW_24V_2(1)
#define PW_24V_1_OFF PW_24V_1(0)
#define PW_24V_2_OFF PW_24V_2(0)

void pw_supply_adc_init();
float get_pw_supply_voltage();

#endif
