#ifndef _MICOFLOW_H
#define _MICOFLOW_H

#include "board.h"
#include "SerialPort.h"

#define MICOLINK_LEN 27
#define MICOLINK_HEAD 0xEF
#define MICOLINK_FLOW_DEV_ID 0x0F
#define MICOLINK_FLOW_SYS_ID 0x00
#define MICOLINK_FLOW_MSG_ID 0x51

void MicoParseTask(const void* argument);


class MicoFlow : public SerialPort
{
private:
	
	
public:
	
	
	typedef struct 
	{
		float x;
		float y;
		float z;
		float v_x;
		float l_v_x;
		float v_y;
		float l_v_y;
		float hgt;
		
		float last_sys_tim;
		float last_board_tim;
		float sys_d_t;
		float board_d_t;
		float hgt_offset;
		uint32_t pkg_round;
		uint64_t pkg_num;
	}FlowDat;

	FlowDat flow_dat;
	
	uint8_t data[MICOLINK_LEN];
	typedef struct 
	{
		uint8_t head;
		uint8_t device_id;
		uint8_t sys_id;
		uint8_t msg_id;
		uint8_t pkg_id;
		uint8_t length;
		

		uint32_t  time_ms;			    // 系统时间 ms
		uint32_t  distance;			    // 距离(mm) 最小值为10，0表示数据不可用
		uint8_t   strength;	            // 信号强度
		uint8_t   reserved1;	        // 预留
		uint8_t   tof_status;	        // 状态
		uint8_t  reserved2;			    // 预留
		int16_t   flow_vel_x;	        // 光流速度x轴
		int16_t   flow_vel_y;	        // 光流速度y轴
		uint8_t   flow_quality;	        // 光流质量
		uint8_t   flow_status;	        // 光流状态
		uint16_t  reserved3;	        // 预留
		
		
		uint8_t sum;
	}FlowRawDat;

		
	
	FlowRawDat raw_dat;
	uint8_t check_sum();
	void parse();
	MicoFlow() : SerialPort({115200,&huart7,data,
    NULL,MICOLINK_LEN,0,{0,0,0}}, MicoParseTask, 128){};
	
	
};


extern MicoFlow board_flow;
#endif
