#include "led_task.h"
#include "motor.h"
#include "sbus.h"
#include "CAN_Motor.h"

RGB_Led board_led = RGB_Led();

const RGB_Led::RGB_Color RGB_Led::main_color; // zero_two
const RGB_Led::RGB_Color RGB_Led::err_color;
const RGB_Led::RGB_Color RGB_Led::init_color;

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

	// test_data.write_dat(buf2);

	/* Infinite loop */
	for (;;)
	{
		//motor1->setCurrent(test_current);
		board_rc.remoter_online_check();

		H7_ctrBoard.sysTickTime = sysTimer_getTimeUs();
		//Motor::sendCanMsg();
		CAN_Motor::motorUpdate();

		while (H7_ctrBoard.force_reboot);	//reboot the board when asked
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
		if (H7_ctrBoard.board_state & BOARD_IMU_CALI)
		{
			_ledWorkState = colorful_twinkle;
		}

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

		HAL_IWDG_Refresh(&hiwdg1); // feed the iwdg
		osDelay(2);
	}
}

RGB_Led::RGB_Led() : RTOS_Task(this->LedTask_Entry, osPriorityHigh, LED_TASK_BUF_SIZE, static_task)
{

	rgbColor = main_color;
	ledWorkState = breath_twinkle;
}
