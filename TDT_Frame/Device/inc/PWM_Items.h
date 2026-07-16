#ifndef _PWM_ITEMS_H
#define _PWM_ITEMS_H

#include "board.h"

#define PWM_CH1 TIM1->CCR3
#define PWM_CH2 TIM1->CCR1
#define PWM_CH3 TIM2->CCR3
#define PWM_CH4 TIM2->CCR1

#define PWM_CALI_TIM1 5
#define PWM_CALI_TIM2 9
#define PWM_CALI_TIM3 14


#define PWM_INIT_TIM1 1
#define PWM_INIT_TIM2 2

#define PWM_MOTOR_CALI 1


typedef enum
{
	in_pull_up,
	in_pull_dn,
	in_float
}in_mod;
class In_Item
{
public:
	static In_Item* in_list[4];
	static uint8_t in_num;
	uint8_t val;
	uint8_t ch;
	in_mod mod;
	In_Item(uint8_t ch_, in_mod mod_)
	{
		ch = ch_;
		mod_ = mod;
		in_list[in_num] = this;
		in_num++;
	}
	static void init();
	uint8_t value();
	
};

class PWM_Item
{
public:
	
/**
 * @brief Constructor of the PWM_Item class.
 *
 * This constructor is used to create a PWM_Item object and perform related initialization operations based on the passed channel number.
 *
 * @param channel_ The PWM channel number to be set, with a valid range of 0 to 3 (which maps to channels 1 to 4 on the actual hardware).
 *  - When channel_ is 0, it maps to channel 1 on the actual hardware.
 *  - When channel_ is 1, it maps to channel 2 on the actual hardware.
 *  - When channel_ is 2, it maps to channel 3 on the actual hardware.
 *  - When channel_ is 3, it maps to channel 4 on theactual hardware.
 */
PWM_Item(uint8_t channel_)
{		
	
	pwm_items_list[pwm_items_num] = this;
	channel = channel_;
	pwm_items_num++;
	
}
	volatile uint8_t channel = 1;
	uint16_t ccr;
	uint16_t deforceCCR = 0;
	static PWM_Item* pwm_items_list[4];
	static uint8_t pwm_items_num;
	static uint8_t pwm_init_ok;
	static void pwm_start();	
	static void pwm_update();
	virtual uint8_t init(){return 1;};
	
	
};

class brushless_motor : public PWM_Item
{
public:
	float init_tim = 0;
	brushless_motor(uint8_t _channel_) : PWM_Item(_channel_)
	{
		
		deforceCCR = RST_THR;
	}
	uint8_t init() override;
	void ctrlThr(float thr)
	{
		thr = LIMIT_MIN_MAX(thr,0,100);
		this->ccr = thr*(HIGH_THR - LOW_THR)/100 + LOW_THR;
	}
		
};

class servo : public PWM_Item
{
public:
	servo(uint8_t channel_) : PWM_Item(channel_){deforceCCR = 1500;}
	void ctrlAng180(float ang)
	{
		ang = LIMIT_MIN_MAX(ang,0,180);
		this->ccr = ang*2000/180 + 500;
	}
	void ctrlAng270(float ang)
	{
		ang = LIMIT_MIN_MAX(ang,0,270);
		this->ccr = ang*2000/270 + 500;
	}
};


#endif

