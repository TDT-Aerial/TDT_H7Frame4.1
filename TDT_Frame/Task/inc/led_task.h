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
#define SEMIBREVE_LENGTH 700/2
#define HALF_NOTE_LENGTH SEMIBREVE_LENGTH/2
#define CROTCHET_LENGTH HALF_NOTE_LENGTH/2
#define QUAVER_LENGTH CROTCHET_LENGTH/2
#define BASE_NOTE_ARR 4778 //C###4
#define STOP_PERSENT 0.25

typedef struct
{
	uint16_t note_value;
	uint8_t tone;
	int8_t rising_falling_tone;
}music_note;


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
	static constexpr const RGB_Color deforce_color = {70, 70, 0};
	
	static void id_twinkle_mod();
	static void colorful_twinkle_mod();
	static void breath_twinkle_mod();
	
	
public:
	RGB_Led();
	void music_play();
	void playMusic(music_note* note_list_, uint8_t len);
	music_note* note_list;
	uint8_t note_list_len = 0;
	uint32_t music_play_tim = 0;
	uint32_t music_note_index = 0;
	uint8_t music_playing = 0;
	
	music_note start_voice[9];
	music_note deforce_voice[3];
	music_note onforce_voice[3];

};

extern RGB_Led board_led;


#endif
