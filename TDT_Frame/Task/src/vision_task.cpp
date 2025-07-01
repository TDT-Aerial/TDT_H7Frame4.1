#include "vision_task.h"



//vision_recv_data vis_recv_dat;
//vision_send_data vis_send_dat;
//SerialPort::SerialPort_Config vision_port_config
uint8_t vis_recv_buf[VIS_RECV_BUF_LEN];
vision_port board_vision = vision_port();
TimeSimultaneity vis_time_match(1, sizeof(vec2f), 460800);
void vision_dat_recv_task(void const* argument)
{
    board_vision.SerialPort_Begin();
    for (;;)
    {
        board_vision.SerialPort_Wait();
		
    }
}


void vision_port::SerialPort_Handler(uint8_t* data, uint16_t len)
{
	
	
//	rx_freq = 1.0f/((float)SerialPort_recvTime()/1e6f - last_rx_time);
//	last_rx_time = (float)SerialPort_recvTime()/1e6f;
	float recvTime = (float)SerialPort_recvTime()/1e6f;
	this->handle_tim = sysTimer_getTimeS() - recvTime;
	if (Verify_CRC16_Check_Sum((uint8_t*)&vis_recv_buf, sizeof(vis_recv_dat)))
	{
		if (vis_recv_buf[0] == 0xA5 && (vis_recv_buf[sizeof(vis_recv_dat) - 1] != 0 || vis_recv_buf[sizeof(vis_recv_dat) - 1] != 0))
		{
			rx_freq = 1.0f/(sysTimer_getTimeS() - last_rx_time);
			//rx_freq = (sysTimer_getHalTimeS() - last_rx_time);
			last_rx_time = sysTimer_getTimeS();
			memcpy(vis_recv_dat.data,vis_recv_buf,VIS_RECV_BUF_LEN);
			vis_time_match.timeFixed(vis_recv_dat.vision_recv_struct.recvTime, sizeof(vis_recv_dat),recvTime);
			this->tim_err = vis_recv_dat.vision_recv_struct.recvTime - (recvTime + fixed_time);
			fixed_time = vis_recv_dat.vision_recv_struct.recvTime -  recvTime;
			
		}
	}
	
//	if (vis_recv_buf[0] == 0xA5)
//	{
//		memcpy(vis_recv_dat.data,vis_recv_buf,VIS_RECV_BUF_LEN);
//		//vis_time_match.timeFixed(vis_recv_dat.vision_recv_struct.recvTime, sizeof(vis_recv_dat),recvTime);
//	}
	
}

void vision_port::SerialPort_Send()
{
	tx_freq = 1.0f/(sysTimer_getHalTimeS() - last_tx_time);
	last_tx_time = sysTimer_getHalTimeS();
	
	vis_send_dat.vision_send_struct.frameHeader = 0xA5;
	//vis_send_dat.vision_send_struct.type = 5;
	vis_send_dat.vision_send_struct.nominalBulletSpeed = 30;
	vis_send_dat.vision_send_struct.bulletSpeed = (vis_send_dat.vision_send_struct.bulletSpeed < 10)?20:vis_send_dat.vision_send_struct.bulletSpeed;
	
	// vision
	
	vis_time_match.top(this->imu_tim) << (vec2f({this->vis_send_yaw, this->vis_send_pit}));

	vis_time_match.writeData((char*)vis_send_dat.vision_send_struct.gimbalTimeStamp, sizeof(vis_send_dat.vision_send_struct.gimbalTimeStamp),1);
	Append_CRC16_Check_Sum(vis_send_dat.data, sizeof(vis_send_dat));
	
	USART_Port_Send(this->serialPort_uartId, Port_config.tx_buff, Port_config.tx_len);
}

void vision_port::vis_online_check()
{
	if (sysTimer_getTimeS() - last_rx_time > VIS_OFFLINE_TIM/1e6f)
	{
		this->vis_online = 0;
	}
	else
	{
		this->vis_online = 1;
	}
}