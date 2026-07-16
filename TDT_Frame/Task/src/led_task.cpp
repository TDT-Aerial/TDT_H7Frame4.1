#include "led_task.h"
#include "motor.h"
#include "sbus.h"
#include "CAN_Motor.h"
#include "OLED.h"
#include "PWM_Items.h"
#include <math.h>
#include "vision_task.h"


RGB_Led board_led = RGB_Led();

const RGB_Led::RGB_Color RGB_Led::main_color; // zero_two
const RGB_Led::RGB_Color RGB_Led::err_color;
const RGB_Led::RGB_Color RGB_Led::init_color;
const RGB_Led::RGB_Color RGB_Led::deforce_color;

void RGB_Led::id_twinkle_mod()
{
	if (board_led.twinkle_tim < board_led.id)
	{
		if (board_led.led_runtim < board_led.flash_tim)
		{
			WS2812_Ctrl(board_led.rgbColor.R, board_led.rgbColor.G, board_led.rgbColor.B);
		}
		if (board_led.led_runtim > board_led.flash_tim)
		{
			WS2812_Ctrl(0, 0, 0);
		}
		if (board_led.led_runtim > 2 * board_led.flash_tim)
		{
			board_led.twinkle_tim++;
			board_led.led_runtim = 0;
		}
	}
	else
	{
		if (board_led.led_runtim > board_led.interval_tim)
		{
			board_led.twinkle_tim = 0;
			board_led.led_runtim = 0;
		}
	}
}

void RGB_Led::colorful_twinkle_mod()
{
	RGB_Color tmp_color;
	float tim_fac1 = sinf(board_led.led_runtim * 3.14 / board_led.interval_tim);
	float tim_fac2 = sinf(board_led.led_runtim * 3.14 / board_led.interval_tim + 3.14 / 3);
	float tim_fac3 = sinf(board_led.led_runtim * 3.14 / board_led.interval_tim + 6.28 / 3);
	tmp_color.R = MAIN_LUMINANCE * tim_fac1;
	tmp_color.G = MAIN_LUMINANCE * tim_fac2;
	tmp_color.B = MAIN_LUMINANCE * tim_fac3;
	WS2812_Ctrl(tmp_color.R, tmp_color.G, tmp_color.B);
}

void RGB_Led::breath_twinkle_mod()
{
	RGB_Color tmp_color;
	float tim_fac = sinf(board_led.led_runtim * 3.14 / board_led.interval_tim);
	tmp_color.R = board_led.rgbColor.R * tim_fac;
	tmp_color.G = board_led.rgbColor.G * tim_fac;
	tmp_color.B = board_led.rgbColor.B * tim_fac;
	WS2812_Ctrl(tmp_color.R, tmp_color.G, tmp_color.B);
}

// float test_current = 0;
// extern DJI_Motor *motor1;
/// @brief call back of the led task
/// @param argument 
void RGB_Led::LedTask_Entry(void const *argument)
{

	
	H7_ctrBoard.init();
	PWM_Item::pwm_start();
	In_Item::init();
	// test_data.write_dat(buf2);

	/* Infinite loop */
	for (;;)
	{
		
		
		
		static uint64_t last_can1_tx_num;
		static uint64_t last_can2_tx_num;
		static uint16_t can_count_div_tim = 0;
		if (can_count_div_tim == 500)
		{
			can_count_div_tim  = 0;
			H7_ctrBoard.can1_tx_freq = (float)(can1_send_num - last_can1_tx_num);
			last_can1_tx_num = can1_send_num ;
			H7_ctrBoard.can2_tx_freq = (float)(can2_send_num - last_can2_tx_num);
			last_can2_tx_num = can2_send_num ;
		}
		canCheck();
		can_count_div_tim ++;
		static uint8_t last_deforce_flag = REMOTER_USED;
		if (last_deforce_flag  && !H7_ctrBoard.deforceFlag)
		{
			board_led.playMusic(board_led.onforce_voice, 3);
		}
		if (!last_deforce_flag  && H7_ctrBoard.deforceFlag)
		{
			board_led.playMusic(board_led.deforce_voice, 3);
		}
		
		last_deforce_flag = H7_ctrBoard.deforceFlag;
		
		H7_ctrBoard.pw_voltage = get_pw_supply_voltage(); 
		
		board_vision.vis_online_check();
		PWM_Item::pwm_update();
		//motor1->setCurrent(test_current);
		board_rc.remoter_online_check();

		H7_ctrBoard.sysTickTime = sysTimer_getTimeS();
		

		if (H7_ctrBoard.force_reboot)	//reboot the board when asked
		{
			HAL_NVIC_SystemReset();
		}
		
		
		board_led.led_runtim += 2;
		led_work_state _ledWorkState = board_led.ledWorkState;

		if (H7_ctrBoard.board_state)
		{
			board_led.rgbColor = init_color;
			_ledWorkState = breath_twinkle;
		}
		else
		{
			
			board_led.rgbColor = main_color;
			
		}
		if (H7_ctrBoard.board_state_err)
		{
			board_led.rgbColor = err_color;
			_ledWorkState = id_twinkle;
			board_led.id = H7_ctrBoard.board_state_err;
		}
		else
		{
			board_led.rgbColor = main_color;
		}
		if (H7_ctrBoard.deforceFlag)
				board_led.rgbColor = deforce_color;
		
		if (H7_ctrBoard.board_state & BOARD_IMU_CALI)
		{
			_ledWorkState = colorful_twinkle;
		}
		
		BSP_UserKey_Detect();
		H7_ctrBoard.board_key = keyState;
//		if (H7_ctrBoard.board_key == N_KEY)
//			_ledWorkState = (_ledWorkState == id_twinkle) ? breath_twinkle : id_twinkle;
		
		
		
		switch (_ledWorkState)
		{
		case id_twinkle:
			id_twinkle_mod();
			break;
		case colorful_twinkle:
			colorful_twinkle_mod();
			break;
		case breath_twinkle:
			breath_twinkle_mod();
			break;
		}
		board_led.music_play();
		HAL_IWDG_Refresh(&hiwdg1); // feed the iwdg
		osDelay(2);
	}
}

void RGB_Led::music_play()
{
	if (music_playing && note_list_len !=0)
	{
		TIM12->CCR2 = 50;
		if (this->music_play_tim == 0)
		{
			if (note_list[music_note_index].tone > 12)
			{
				TIM12->CCR2 = 0;
			}
			else
			{
				TIM12->ARR = (uint32_t)((float)BASE_NOTE_ARR*pow(1.05946,-note_list[music_note_index].rising_falling_tone*12-(note_list[music_note_index].tone-1)));
			}
		}
		this->music_play_tim++;
		if (this->music_play_tim >= (float)note_list[music_note_index].note_value*(1-STOP_PERSENT))
		{
			TIM12->CCR2 = 0;
		}
		if (this->music_play_tim >= note_list[music_note_index].note_value)
		{
			this->music_play_tim = 0;
			music_note_index++;
			if (music_note_index >= note_list_len)
			{
				music_playing = 0;
				music_note_index = 0;
			}
		}
	}
	else
	{
		TIM12->CCR2 = 0;
		this->music_play_tim = 0;
	}
}

void RGB_Led::playMusic(music_note* note_list_, uint8_t len)
{
	music_playing = 1;
	note_list = note_list_;
	note_list_len = len;
	
	
}
RGB_Led::RGB_Led() : RTOS_Task(this->LedTask_Entry, osPriorityRealtime, LED_TASK_BUF_SIZE, static_task)
{

	rgbColor = main_color;
	ledWorkState = breath_twinkle;
	
	
//	static music_note little_star[42];
	uint8_t i = 0;
	start_voice[i] = {CROTCHET_LENGTH, 5, 0};
	i++;
	start_voice[i] = {CROTCHET_LENGTH, 6, 0};
	i++;
	start_voice[i] = {CROTCHET_LENGTH, 6, 0};
	i++;
	start_voice[i] = {CROTCHET_LENGTH, 6, 0};
	i++;
	start_voice[i] = {CROTCHET_LENGTH, 6, 0};
	i++;
	start_voice[i] = {HALF_NOTE_LENGTH, 3, 0};
	i++;
	start_voice[i] = {CROTCHET_LENGTH, 2, 0};
	i++;
	start_voice[i] = {CROTCHET_LENGTH, 3, 0};
	i++;
	start_voice[i] = {SEMIBREVE_LENGTH, 2, 0};
	i++;
//	start_voice[i] = {CROTCHET_LENGTH, 5, 0};
//	i++;
//	start_voice[i] = {CROTCHET_LENGTH, 6, 0};
//	i++;
//	start_voice[i] = {CROTCHET_LENGTH, 6, 0};
//	i++;
//	start_voice[i] = {CROTCHET_LENGTH, 6, 0};
//	i++;
//	start_voice[i] = {CROTCHET_LENGTH, 6, 0};
//	i++;
//	start_voice[i] = {HALF_NOTE_LENGTH, 3, 0};
//	i++;
//	start_voice[i] = {CROTCHET_LENGTH, 2, 0};
//	i++;
//	start_voice[i] = {CROTCHET_LENGTH, 3, 0};
//	i++;
//	start_voice[i] = {HALF_NOTE_LENGTH, 2, 0};
//	i++;
//	start_voice[i] = {SEMIBREVE_LENGTH, 1, 0};
//	i++;
	
	
	i = 0;
	deforce_voice[i] = {CROTCHET_LENGTH, 3, 0};
	i++;
	deforce_voice[i] = {CROTCHET_LENGTH, 2, 0};
	i++;
	deforce_voice[i] = {CROTCHET_LENGTH, 1, 0};
	i++;
	i = 0;
	onforce_voice[i] = {CROTCHET_LENGTH, 1, 0};
	i++;
	onforce_voice[i] = {CROTCHET_LENGTH, 2, 0};
	i++;
	onforce_voice[i] = {CROTCHET_LENGTH, 3, 0};
	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 1, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 1, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 5, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 5, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 6, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 6, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH*2, 5, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 4, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 4, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 3, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 3, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 2, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 2, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH*2, 1, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 5, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 5, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 4, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 4, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 3, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 3, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH*2, 2, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 5, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 5, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 4, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 4, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 2, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 2, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH*2, 1, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 1, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 1, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 5, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 5, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 6, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 6, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH*2, 5, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 4, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 4, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 3, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 3, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 2, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH, 2, 0};
//	i++;
//	little_star[i] = {SEMIBREVE_LENGTH*2, 1, 0};
	playMusic(start_voice, 9);
}
