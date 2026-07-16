#include "vision_task.h"



//vision_recv_data vis_recv_dat;
//vision_send_data vis_send_dat;
//SerialPort::SerialPort_Config vision_port_config
#include "Board_IMU_Task.h"
#include "AGV_Task.h"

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
	float recvTime = (float)SerialPort_recvTime()/1e6f;
	this->handle_tim = sysTimer_getTimeS() - recvTime;
<<<<<<< Updated upstream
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
=======
	memcpy(vis_recv_dat.data, vis_recv_buf, VIS_RECV_BUF_LEN);
	if (vis_recv_buf[0] == 0x03 && vis_recv_buf[1] == 0xFC&& Verify_CRC16_Check_Sum((uint8_t*)&vis_recv_buf, sizeof(vis_recv_dat)))
	{
//		vis_unpack_tim = sysTimer_getTimeS();
//		vx_tmp = vis_recv_dat.vision_recv_struct.vx[0]<<8|vis_recv_dat.vision_recv_struct.vx[1];
//		vy_tmp = vis_recv_dat.vision_recv_struct.vy[0]<<8|vis_recv_dat.vision_recv_struct.vy[1];
//		yaw_tmp = vis_recv_dat.vision_recv_struct.yaw[0]<<8|vis_recv_dat.vision_recv_struct.yaw[1];
//		yaw_gyro_tmp = vis_recv_dat.vision_recv_struct.yaw_gyro[0]<<16|vis_recv_dat.vision_recv_struct.yaw_gyro[1]<<8|vis_recv_dat.vision_recv_struct.yaw_gyro[2];
//		agv.vision.vx = (float)vx_tmp/1e3f - 4;
//		agv.vision.vy = (float)vy_tmp/1e3f - 4;
//		agv.vision.yaw = (float)yaw_tmp/1e2f - 180;
//		agv.vision.yaw_gyro = ((float)yaw_gyro_tmp/1e2f - 360)*AGV_PI/180;
//		agv.vision.global = vis_recv_dat.vision_recv_struct.global;
		
>>>>>>> Stashed changes
	}
	
}

void vision_port::SerialPort_Send()
{
//	tx_freq = 1.0f/(sysTimer_getHalTimeS() - last_tx_time);
//	last_tx_time = sysTimer_getHalTimeS();
//	
//	vis_send_dat.vision_send_struct.header = 0x03;
//	vis_send_dat.vision_send_struct.header2 = 0xFC;
//	int16_t vx_tmp,vy_tmp,ax_tmp,ay_tmp,yaw_tmp;
//	vx_tmp = (int16_t)(agv.real_vx + 4)*1e3f;
//	vy_tmp = (int16_t)(agv.real_vy + 4)*1e3f;
//	ax_tmp = (int16_t)(board_imu.attitude_data.acc[IMU_X_ADDRESS_OFFSET] + 5)*1e3f;
//	ay_tmp = (int16_t)(board_imu.attitude_data.acc[IMU_Y_ADDRESS_OFFSET] + 5)*1e3f;
//	yaw_tmp = (int16_t)(board_imu.attitude_data.yaw_overRound + 180)*1e2f;
//	vis_send_dat.vision_send_struct.vx[0] = (uint8_t)(vx_tmp>>8)&0xFF;
//	vis_send_dat.vision_send_struct.vx[1] = (uint8_t)(vx_tmp)&0xFF;
//	vis_send_dat.vision_send_struct.vy[0] = (uint8_t)(vy_tmp>>8)&0xFF;
//	vis_send_dat.vision_send_struct.vy[1] = (uint8_t)(vy_tmp)&0xFF;
//	vis_send_dat.vision_send_struct.ax[0] = (uint8_t)(ax_tmp>>8)&0xFF;
//	vis_send_dat.vision_send_struct.ax[1] = (uint8_t)(ax_tmp)&0xFF;
//	vis_send_dat.vision_send_struct.ay[0] = (uint8_t)(ay_tmp>>8)&0xFF;
//	vis_send_dat.vision_send_struct.ay[1] = (uint8_t)(ay_tmp)&0xFF;
//	vis_send_dat.vision_send_struct.yaw[0] = (uint8_t)(yaw_tmp>>8)&0xFF;
//	vis_send_dat.vision_send_struct.yaw[1] = (uint8_t)(yaw_tmp)&0xFF;
//	Append_CRC16_Check_Sum(vis_send_dat.data, sizeof(vis_send_dat));
	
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