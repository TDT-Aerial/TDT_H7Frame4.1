#include "Robolink_Port.h"
#include "BMI088Middleware.h"

uint8_t robolink_recv_buf[ROBOLINK_MAX_RECV_LEN];
uint8_t robolink_send_buf[ROBOLINK_MAX_RECV_LEN];

robolink_port link_port;


void robolink_dat_recv_task(void const* argument)
{
	link_port.SerialPort_Begin();
	while (1)
	{
		link_port.SerialPort_Wait();
		link_port.master_node.dn_port_handle(robolink_recv_buf);
		
		
		//curr += 0.001f;
	}
	
}
//uint8_t pack_cur_ctrl(uint8_t* buf, float cur_);
//	uint8_t pack_spd_ctrl(uint8_t* buf, float spd_);
//	uint8_t pack_ang_ctrl(uint8_t* buf, float ang_);
//	uint8_t pack_pid_set(uint8_t* buf, pid_set_dat pid_dat_);
void robo_motor::set_current(float cur)
{
	link_port.SerialPort_Send_Len(this->pack_cur_ctrl(robolink_send_buf, cur));
	BMI088_delay_us(100);
	
}

void robo_motor::set_speed(float spd)
{
	link_port.SerialPort_Send_Len(this->pack_spd_ctrl(robolink_send_buf, spd));
	BMI088_delay_us(100);
}

void robo_motor::set_angle(float ang)
{
	link_port.SerialPort_Send_Len(this->pack_ang_ctrl(robolink_send_buf, ang));
	BMI088_delay_us(100);
}

void robo_motor::set_pid()
{
	link_port.SerialPort_Send_Len(this->pack_pid_set(robolink_send_buf, this->pid_dat));
	BMI088_delay_us(100);
}