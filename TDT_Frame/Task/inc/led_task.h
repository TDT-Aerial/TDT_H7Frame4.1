#ifndef _LED_TASK_H
#define _LED_TASK_H

#include "board.h"
#include "math.h"
#include "RTOS_Task.h"
//#include "flash_var.h"
//#include "MahonyAHRS.h"
//#include "frame_can.h"
//#include "sbus.h"
#define MAIN_LUMINANCE 70

class RGB_Led : public RTOS_Task
{

	friend class board;
private:
	typedef enum
	{
		id_twinkle,
		colorful_twinkle,
		breath_twinkle
	}led_work_state;
	led_work_state ledWorkState;
	typedef struct
	{
		uint8_t R;
		uint8_t G;
		uint8_t B;
	}RGB_Color;
	RGB_Color rgbColor;
	uint8_t id = 2;
	uint32_t interval_tim = 500;	//间隔时间
	uint32_t flash_tim = 100;
	

	static void LedTask_Entry(void const * argument);
	
	private:
	uint32_t led_runtim;	//led任务运行计数变量
	uint8_t twinkle_tim;	//led闪烁计数变量
	static constexpr const RGB_Color main_color = {70, 20, 30};		//zero_two
	static constexpr const RGB_Color err_color = {70, 0, 0};
	static constexpr const RGB_Color init_color = {0, 70, 0};
	
	static void id_twinkle_mod();
	static void colorful_twinkle_mod();
	static void breath_twinkle_mod();
public:
	RGB_Led();

};




#endif
