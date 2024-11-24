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
		board_vision.SerialPort_Handler(NULL,0);
    }
}


void vision_port::SerialPort_Handler(uint8_t* data, uint8_t len)
{
	float recvTime = SerialPort_recvTime()/1e6f;
	
	if (vis_recv_buf[0] == 0xA5 && Verify_CRC16_Check_Sum((uint8_t*)&vis_recv_buf, sizeof(vis_recv_dat)))
	{
		memcpy(vis_recv_dat.data,vis_recv_buf,VIS_RECV_BUF_LEN);
		vis_time_match.timeFixed(vis_recv_dat.vision_recv_struct.recvTime, sizeof(vis_recv_dat),recvTime);
		fixed_time = vis_recv_dat.vision_recv_struct.recvTime -  recvTime;
	}
//	if (vis_recv_buf[0] == 0xA5)
//	{
//		memcpy(vis_recv_dat.data,vis_recv_buf,VIS_RECV_BUF_LEN);
//		//vis_time_match.timeFixed(vis_recv_dat.vision_recv_struct.recvTime, sizeof(vis_recv_dat),recvTime);
//	}
	
}

void vision_port::SerialPort_Send()
{
	vis_send_dat.vision_send_struct.frameHeader = 0xA5;
	vis_send_dat.vision_send_struct.nominalBulletSpeed = 30;
	vis_time_match.writeData((char*)vis_send_dat.vision_send_struct.gimbalTimeStamp, sizeof(vis_send_dat.vision_send_struct.gimbalTimeStamp),1);
	Append_CRC16_Check_Sum(vis_send_dat.data, sizeof(vis_send_dat));
	
	USART_Port_Send(this->serialPort_uartId, Port_config.tx_buff, Port_config.tx_len);
}