#include "sbus.h"

uint8_t RC::rx_buff[BUFF_SIZE] = {0};	//the buff of data recieved for the remoter
RC board_rc = RC();

void RC_HandleTask(const void* agument)
{
	
	for(;;)
	{	
		USART_Port_Wait(U5ID_IN_FEATURE_LIST);
		board_rc.sbus_frame_parse(&board_rc.remoter, RC::rx_buff);
		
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
void RC::dbus_frame_parse(remoter_t *remoter, uint8_t *buf)
{
	remoter->rc.ch[0] = my_deathzoom_sbus(((buf[0] | (buf[1] << 8)) & 0x07ff)-1024,5); //Channel 0
	remoter->rc.ch[1] = my_deathzoom_sbus((((buf[1] >> 3) | (buf[2] << 5)) & 0x07ff) - 1024, 5); //Channel 1
	remoter->rc.ch[2] = my_deathzoom_sbus((((buf[2] >> 6) | (buf[3] << 2) | (buf[4] << 10)) & 0x07ff) - 1024, 5); //Channel 2
	remoter->rc.ch[3] = my_deathzoom_sbus((((buf[4] >> 1) | (buf[5] << 7)) & 0x07ff) - 1024, 5); //Channel 3	
	remoter->rc.ch[4] = ((buf[5] >> 4) & 0x000C) >> 2; //Switch left
	remoter->rc.ch[5] = ((buf[5] >> 4) & 0x0003); //Switch right
	remoter->rc.ch[11] = -1*my_deathzoom_sbus(((buf[16] | (buf[17] << 8)) & 0x07ff)-1024,5); //Channel 11


	remoter->rc.ch[6] = ((buf[6]) | (buf[7] << 8)); //x
	remoter->rc.ch[7] = -((buf[8]) | (buf[9] << 8)); //y
	remoter->rc.ch[12] = ((buf[10]) | (buf[11] << 8)); //z
	remoter->rc.ch[8] = buf[12];
	remoter->left_jump = remoter->rc.ch[8];
	remoter->rc.ch[9] = buf[13];
	remoter->Right_jump = remoter->rc.ch[9];
	remoter->wheelCode += remoter->rc.ch[12];

	remoter->rc.ch[10] = buf[14] | (buf[15] << 8);

	remoter->dbus_joy.SW1 = (SWPos)remoter->rc.ch[4];
	remoter->dbus_joy.SW2 = (SWPos)remoter->rc.ch[5];

	remoter->main_channels.ail = remoter->rc.ch[UAV_DBUS_AIL_CH];
	remoter->main_channels.ele = remoter->rc.ch[UAV_DBUS_ELE_CH];
	remoter->main_channels.rud = remoter->rc.ch[UAV_DBUS_RUB_CH];
	remoter->main_channels.thr = remoter->rc.ch[UAV_DBUS_THR_CH];

	if (remoter->online)
	{
		if (this->remoter.dbus_joy.SW2 == Down)
		{
			H7_ctrBoard.deforceFlag = 0;
		}
		else
		{
			H7_ctrBoard.deforceFlag = 1;
		}
	}
}


/// @brief start the port of the serial
void RC::rc_init()
{
	usart_port_init(100000, &huart5, rx_buff, BUFF_SIZE);
	
}



/// @brief Process Serial Data Under the SBUS Protocol
/// @param remoter the handle of the remoter
/// @param buf the data recieved by the serial port
/// @note :this function will switch to the @dbus_frame_parse function after checking the data
void RC::sbus_frame_parse(remoter_t *remoter, uint8_t *buf)
{
    if ((buf[0] != SBUS_HEAD) || (buf[24] != SBUS_END))
	{
		remoter->ctrlMod = dbus;
		dbus_frame_parse(remoter,buf);
        return;
	}
	remoter->ctrlMod = sbus;
#if REMOTER_USED
    if (remoter->online)
	{
		if (this->remoter.ctrlMod == sbus)
		{
			if (this->remoter.sbus_joy.SWA == Down)
			{
				H7_ctrBoard.deforceFlag = 0;
			}
			else
			{
				H7_ctrBoard.deforceFlag = 1;
			}
		}
		else
		{
			if (this->remoter.dbus_joy.SW1 == Down)
			{
				H7_ctrBoard.deforceFlag = 1;
			}
			else
			{
				H7_ctrBoard.deforceFlag = 0;
			}
		}
	}
#else
	H7_ctrBoard.deforceFlag = 0;
#endif
    remoter->rc.ch[0] = ((buf[1] | buf[2] << 8) & 0x07FF);
    remoter->rc.ch[1] = ((buf[2] >> 3 | buf[3] << 5) & 0x07FF);
    remoter->rc.ch[2] = ((buf[3] >> 6 | buf[4] << 2 | buf[5] << 10) & 0x07FF);
    remoter->rc.ch[3] = ((buf[5] >> 1 | buf[6] << 7) & 0x07FF);
    remoter->rc.ch[4] = ((buf[6] >> 4 | buf[7] << 4) & 0x07FF);
    remoter->rc.ch[5] = ((buf[7] >> 7 | buf[8] << 1 | buf[9] << 9) & 0x07FF);
    remoter->rc.ch[6] = ((buf[9] >> 2 | buf[10] << 6) & 0x07FF);
    remoter->rc.ch[7] = ((buf[10] >> 5 | buf[11] << 3) & 0x07FF);
    remoter->rc.ch[8] = ((buf[12] | buf[13] << 8) & 0x07FF);
    remoter->rc.ch[9] = ((buf[13] >> 3 | buf[14] << 5) & 0x07FF);

	remoter->main_channels.ail = my_deathzoom_sbus(remoter->rc.ch[UAV_SBUS_AIL_CH] - SBUS_MID_VALUE);
	remoter->main_channels.ele = my_deathzoom_sbus(remoter->rc.ch[UAV_SBUS_ELE_CH] - SBUS_MID_VALUE);
	remoter->main_channels.rud = my_deathzoom_sbus(remoter->rc.ch[UAV_SBUS_RUB_CH] - SBUS_MID_VALUE);
	remoter->main_channels.thr = my_deathzoom_sbus(remoter->rc.ch[UAV_SBUS_THR_CH] - SBUS_MID_VALUE);
	
	remoter->sbus_joy.SWA = ch_to_pos(remoter->rc.ch[SBUS_JOY_SWA_CH]); 
	remoter->sbus_joy.SWB = ch_to_pos(remoter->rc.ch[SBUS_JOY_SWB_CH]); 
	remoter->sbus_joy.SWC = ch_to_pos(remoter->rc.ch[SBUS_JOY_SWC_CH]); 
	remoter->sbus_joy.SWD = ch_to_pos(remoter->rc.ch[SBUS_JOY_SWD_CH]); 
	
	remoter->sbus_var.a = remoter->rc.ch[SBUS_VRA_CH];
	remoter->sbus_var.b = remoter->rc.ch[SBUS_VRB_CH];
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
#endif	
}