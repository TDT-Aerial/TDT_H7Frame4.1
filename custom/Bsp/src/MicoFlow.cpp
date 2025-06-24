#include "MicoFlow.h"


#if MICO_FLOW_IF
MicoFlow board_flow = MicoFlow();
#endif

uint8_t u10_tx[] = {"Hallo world!"};

void MicoParseTask(const void* argument)
{
#if MICO_FLOW_IF
    board_flow.SerialPort_Begin();
	board_flow.flow_dat.pkg_round = 0;
	board_flow.flow_dat.hgt_offset = 0;
    while (1)
    {
        board_flow.SerialPort_Wait();
        board_flow.parse();
		board_flow.SerialPort_Send_Buf(u10_tx, 11);
		
    }
#endif   
}



void MicoFlow::parse()
{
	
	
	
	raw_dat.head = data[0];
	raw_dat.device_id = data[1];
	raw_dat.sys_id = data[2];
	raw_dat.msg_id = data[3];
	raw_dat.pkg_id = data[4];
	raw_dat.length = data[5];
	
	raw_dat.time_ms = data[6] | (data[7] << 8) | (data[8] << 16) | (data[9]<<24);
	raw_dat.distance = data[10] | (data[11] << 8) | (data[12] << 16) | (data[13]<<24);
	raw_dat.strength = data[14];
	raw_dat.reserved1 = data[15];
	raw_dat.tof_status = data[16];
	raw_dat.reserved2 = data[17];
	raw_dat.flow_vel_x = data[18] | (data[19]<<8);
	raw_dat.flow_vel_y = data[20] | (data[21]<<8);
	raw_dat.flow_quality = data[22];
	raw_dat.flow_status = data[23];
	raw_dat.reserved3 = data[24] | (data[25]<<8);
	raw_dat.sum = data[26];
	
	
	if (raw_dat.head == MICOLINK_HEAD && raw_dat.device_id == MICOLINK_FLOW_DEV_ID 
		&& raw_dat.sys_id == MICOLINK_FLOW_SYS_ID && raw_dat.msg_id == MICOLINK_FLOW_MSG_ID)	//packeg head check
	{
		this->flow_dat.pkg_num = this->flow_dat.pkg_round * 0xFF + raw_dat.pkg_id;
		if (raw_dat.pkg_id == 0xff)
		{
			this->flow_dat.pkg_round++;
		}
		static uint8_t first_recv = 1;
		
		
		
		this->flow_dat.sys_d_t = (float)raw_dat.time_ms/1000 - this->flow_dat.last_sys_tim;
		this->flow_dat.last_sys_tim = (float)raw_dat.time_ms/1000;
		this->flow_dat.board_d_t = this->SerialPort_recvTime()/1e6f - this->flow_dat.last_board_tim;
		this->flow_dat.last_board_tim = this->SerialPort_recvTime()/1e6f;
		if (raw_dat.tof_status == 1)
			this->flow_dat.hgt = (float)this->raw_dat.distance/1000;
			
		if (raw_dat.flow_status == 1)
		{
			this->flow_dat.v_x = this->flow_dat.hgt*raw_dat.flow_vel_x/1000;
			this->flow_dat.v_y = -this->flow_dat.hgt*raw_dat.flow_vel_y/1000;
			
		}
		
		this->flow_dat.x += (this->flow_dat.v_x + this->flow_dat.l_v_x)*this->flow_dat.sys_d_t/2;
		this->flow_dat.l_v_x = this->flow_dat.v_x;
		this->flow_dat.y += (this->flow_dat.v_y + this->flow_dat.l_v_y)*this->flow_dat.sys_d_t/2;
		this->flow_dat.l_v_y = this->flow_dat.v_y;
		
		if (first_recv)
		{
			this->flow_dat.hgt_offset = this->flow_dat.hgt;
			first_recv = 0;
		}
		else
		{
			this->flow_dat.z = this->flow_dat.hgt - this->flow_dat.hgt_offset;
		}
	}
	
	
}