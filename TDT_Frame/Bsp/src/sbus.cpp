#include "sbus.h"
#include "OLED.h"
#include "Board_IMU_Task.h"



Graphics_Page RC_Page;
Circle left_field;
Circle right_field;
Circle left_var;
Circle right_var;
BinLable sbus_if = BinLable({64-16,32}, "sbus", (uint8_t*)&board_rc.remoter.ctrlMod);
uint8_t RC::rx_buff[BUFF_SIZE] = {0};	//the buff of data recieved for the remoter
RC board_rc = RC();
uint16_t reboot_tim = 0;
void RC_HandleTask(const void* agument)
{
	while (board_rc.protocol_judg(RC::rx_buff))
	{
		USART_Port_Wait(U5ID_IN_FEATURE_LIST);
	}
	for(;;)
	{	
		USART_Port_Wait(U5ID_IN_FEATURE_LIST);
		board_rc.freq = 1.0f/(sysTimer_getTimeS() - board_rc.last_recv_time);
		board_rc.last_recv_time = sysTimer_getTimeS();
		board_rc.sbus_frame_parse(RC::rx_buff);
		
		if (H7_ctrBoard.deforceFlag)
		{
			
			if (board_rc.remoter.main_channels.thr < -400 &&
				board_rc.remoter.main_channels.rud > 400 &&
				board_rc.remoter.main_channels.ail < -400&&
				board_rc.remoter.main_channels.ele < -400)
			{
				reboot_tim++;
				if (reboot_tim >= 100)
				{
					H7_ctrBoard.force_reboot = 1;
				}
			}
			else if(board_rc.remoter.main_channels.thr < -400 &&
				board_rc.remoter.main_channels.rud < -400 &&
				board_rc.remoter.main_channels.ail > 400&&
				board_rc.remoter.main_channels.ele < -400)
			{
				reboot_tim++;
				if (reboot_tim >= 100)
				{
					board_imu.force_cali_flag = 1;
				}
			}
			else if(board_rc.remoter.main_channels.thr > 400 &&
				board_rc.remoter.main_channels.rud < -400 &&
				board_rc.remoter.main_channels.ail > 400&&
				board_rc.remoter.main_channels.ele > 400)
			{
				reboot_tim++;
				if (reboot_tim >= 100)
				{
					hiwdg1.Init.Reload = 0xFFF;

					if (HAL_IWDG_Init(&hiwdg1) != HAL_OK) {
						Error_Handler();
					}
					OSPI_W25Qxx_ChipErase();
					H7_ctrBoard.force_reboot = 1;
					
				}
				
			}
			else
			{
				reboot_tim = 0;
			}
			
		}
		
		left_var.o.x = 25 + left_field.r*(float)board_rc.remoter.main_channels.rud/780;
		left_var.o.y = 16+25 - left_field.r*(float)board_rc.remoter.main_channels.thr/780;
		right_var.o.x = 128 - 25 + left_field.r*(float)board_rc.remoter.main_channels.ail/780;
		right_var.o.y = 16+25 - left_field.r*(float)board_rc.remoter.main_channels.ele/780;
		//osDelay(1);
	}
}



/// @brief Deadzone Algorithm for Eliminating Joystick Noise in Remote Controls
/// @param xx the value to be handled
/// @param zoom death zoom threshold
/// @return the value after handled
inline float RC::my_deathzoom_sbus(float xx, float zoom)
{
	if (xx > 0)
	{
		if (xx < zoom)
		{
			xx = 0;
		}
	}
	else
	{
		if (xx > -zoom)
		{
			xx = 0;
		}
	}
	return (xx);
}


/// @brief Convert Remote Control Channel Values to Switch Gears
/// @param ch the value of the channel
/// @return the gear fo the switch
inline RC::SWPos ch_to_pos(uint16_t ch)
{
	if (ch == 0)
	{
		return RC::Lost;
	}
	if (ch < SBUS_MID_DOWN_THREHOLD)
	{
		return RC::Down;
	}
	if (ch > SBUS_MID_UP_THREHOLD)
	{
		return RC::Up;
	}
	return RC::Mid;
}

/// @brief Process Serial Data Under the DBUS Protocol
/// @param remoter the handle of the remoter
/// @param buf the data recieved by the serial port
void RC::dbus_frame_parse(uint8_t *buf)
{
	remoter.rc.ch[0] = my_deathzoom_sbus(((buf[0] | (buf[1] << 8)) & 0x07ff)-1024,20); //Channel 0
	remoter.rc.ch[1] = my_deathzoom_sbus((((buf[1] >> 3) | (buf[2] << 5)) & 0x07ff) - 1024, 20); //Channel 1
	remoter.rc.ch[2] = my_deathzoom_sbus((((buf[2] >> 6) | (buf[3] << 2) | (buf[4] << 10)) & 0x07ff) - 1024, 20); //Channel 2
	remoter.rc.ch[3] = my_deathzoom_sbus((((buf[4] >> 1) | (buf[5] << 7)) & 0x07ff) - 1024, 20); //Channel 3	
	remoter.rc.ch[4] = ((buf[5] >> 4) & 0x000C) >> 2; //Switch left
	remoter.rc.ch[5] = ((buf[5] >> 4) & 0x0003); //Switch right
	remoter.rc.ch[11] = -1*my_deathzoom_sbus(((buf[16] | (buf[17] << 8)) & 0x07ff)-1024,5); //Channel 11


	remoter.rc.ch[6] = ((buf[6]) | (buf[7] << 8)); //x
	remoter.rc.ch[7] = -((buf[8]) | (buf[9] << 8)); //y
	remoter.rc.ch[12] = ((buf[10]) | (buf[11] << 8)); //z
	remoter.rc.ch[8] = buf[12];
	remoter.left_jump = remoter.rc.ch[8];
	remoter.rc.ch[9] = buf[13];
	remoter.Right_jump = remoter.rc.ch[9];
	remoter.wheelCode += remoter.rc.ch[12];

	remoter.mouse.x = (float)remoter.rc.ch[6];
	remoter.mouse.y = (float)remoter.rc.ch[7];
	remoter.rc.ch[10] = buf[14] | (buf[15] << 8);

	remoter.dbus_joy.SW1 = (SWPos)remoter.rc.ch[4];
	remoter.dbus_joy.SW2 = (SWPos)remoter.rc.ch[5];

	remoter.main_channels.ail = remoter.rc.ch[UAV_DBUS_AIL_CH];
	remoter.main_channels.ele = remoter.rc.ch[UAV_DBUS_ELE_CH];
	remoter.main_channels.rud = remoter.rc.ch[UAV_DBUS_RUB_CH];
	remoter.main_channels.thr = remoter.rc.ch[UAV_DBUS_THR_CH];

	*((uint16_t*)&remoter.keyValue) = remoter.rc.ch[10];

	if (this->remoter.ctrlMod == dbus)
	{
		if (this->remoter.dbus_joy.SW2 == Down)
		{
			H7_ctrBoard.deforceFlag = 1;
		}
		else
		{
			H7_ctrBoard.deforceFlag = 0;
		}
	}
}


/// @brief start the port of the serial
void RC::rc_init()
{
	left_field.r = 20;
	left_field.a1 = 0;
	left_field.a2 = 360;
	left_field.o.x = 25;
	left_field.o.y = 16+25;
	left_field.d_x = 1;
	
	right_field.r = 20;
	right_field.a1 = 0;
	right_field.a2 = 360;
	right_field.o.x = 128 - 25;
	right_field.o.y = 16+25;
	right_field.d_x = 1;
	
	left_var.r = 2;
	left_var.a1 = 0;
	left_var.a2 = 360;
	left_var.o.x = 25;
	left_var.o.y = 16+25;
	left_var.d_x = 1;
	
	right_var.r = 2;
	right_var.a1 = 0;
	right_var.a2 = 360;
	right_var.o.x = 128 - 25;
	right_var.o.y = 16+25;
	right_var.d_x = 1;
	
	RC_Page.addGraphics(&left_field);
	RC_Page.addGraphics(&right_field);
	RC_Page.addGraphics(&left_var);
	RC_Page.addGraphics(&right_var);
	RC_Page.addGraphics(&sbus_if);
	usart_port_init(100000, &huart5, rx_buff, BUFF_SIZE);
	
}


/// @brief judge the protocol used by the remoter
/// @param buf the buff 
/// @return The flag of whether the protocol discrimination process is completed
uint8_t RC::protocol_judg(uint8_t *buf)
{
	H7_ctrBoard.deforceFlag = REMOTER_USED;
	if (sbus_msg_num + dbus_msg_num < 100)
	{
		if ((buf[0] != SBUS_HEAD) || (buf[24] != SBUS_END))
		{
			dbus_msg_num++;
		}
		else
		{
			sbus_msg_num++;
		}
		if (sbus_msg_num > dbus_msg_num)
		{
			remoter.ctrlMod = sbus;
		}
		else
		{
			remoter.ctrlMod = dbus;
		}
		return 1;
		
	}

	return 0;

}

/// @brief Process Serial Data Under the SBUS Protocol
/// @param remoter the handle of the remoter
/// @param buf the data recieved by the serial port
/// @note :this function will switch to the @dbus_frame_parse function after checking the data
void RC::sbus_frame_parse(uint8_t *buf)
{
//    if ((buf[0] != SBUS_HEAD) || (buf[24] != SBUS_END))
//	{
//		remoter.ctrlMod = dbus;
//		dbus_frame_parse(remoter,buf);
//        return;
//	}
//	remoter.ctrlMod = sbus;
	
	
	
	if (remoter.ctrlMod == dbus)
	{
		remoter.ctrlMod = dbus;
		dbus_frame_parse(buf);
        return;
	}

    remoter.rc.ch[0] = ((buf[1] | buf[2] << 8) & 0x07FF);
    remoter.rc.ch[1] = ((buf[2] >> 3 | buf[3] << 5) & 0x07FF);
    remoter.rc.ch[2] = ((buf[3] >> 6 | buf[4] << 2 | buf[5] << 10) & 0x07FF);
    remoter.rc.ch[3] = ((buf[5] >> 1 | buf[6] << 7) & 0x07FF);
    remoter.rc.ch[4] = ((buf[6] >> 4 | buf[7] << 4) & 0x07FF);
    remoter.rc.ch[5] = ((buf[7] >> 7 | buf[8] << 1 | buf[9] << 9) & 0x07FF);
    remoter.rc.ch[6] = ((buf[9] >> 2 | buf[10] << 6) & 0x07FF);
    remoter.rc.ch[7] = ((buf[10] >> 5 | buf[11] << 3) & 0x07FF);
    remoter.rc.ch[8] = ((buf[12] | buf[13] << 8) & 0x07FF);
    remoter.rc.ch[9] = ((buf[13] >> 3 | buf[14] << 5) & 0x07FF);

	remoter.main_channels.ail = my_deathzoom_sbus(remoter.rc.ch[UAV_SBUS_AIL_CH] - SBUS_MID_VALUE, 5);
	remoter.main_channels.ele = my_deathzoom_sbus(remoter.rc.ch[UAV_SBUS_ELE_CH] - SBUS_MID_VALUE, 5);
	remoter.main_channels.rud = my_deathzoom_sbus(remoter.rc.ch[UAV_SBUS_RUB_CH] - SBUS_MID_VALUE, 5);
	remoter.main_channels.thr = my_deathzoom_sbus(remoter.rc.ch[UAV_SBUS_THR_CH] - SBUS_MID_VALUE, 5);
	
	remoter.sbus_joy.SWA = ch_to_pos(remoter.rc.ch[SBUS_JOY_SWA_CH]); 
	remoter.sbus_joy.SWB = ch_to_pos(remoter.rc.ch[SBUS_JOY_SWB_CH]); 
	remoter.sbus_joy.SWC = ch_to_pos(remoter.rc.ch[SBUS_JOY_SWC_CH]); 
	remoter.sbus_joy.SWD = ch_to_pos(remoter.rc.ch[SBUS_JOY_SWD_CH]); 
	
	remoter.sbus_var.a = remoter.rc.ch[SBUS_VRA_CH];
	remoter.sbus_var.b = remoter.rc.ch[SBUS_VRB_CH];
	
	if (this->remoter.sbus_joy.SWA == Down)
	{
		H7_ctrBoard.deforceFlag = 0;
	}
	else
	{
		H7_ctrBoard.deforceFlag = 1;
	}
}



/// @brief check whether the remoter is online
void RC::remoter_online_check()
{
#if REMOTER_USED
	if (sysTimer_getTimeUs() - usart_features_list[U5ID_IN_FEATURE_LIST].time_stamp > SBUS_OUTTIME_THREHOLD)
	{
		this->remoter.online = 0;
		H7_ctrBoard.deforceFlag = 1;
	}
	else
	{
		this->remoter.online = 1;
	}
	//sbus_if.show_if = this->remoter.online;
#endif	
}