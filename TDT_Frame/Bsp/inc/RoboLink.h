#ifndef ROBOLINK_H
#define ROBOLINK_H


#include "board.h"

#define ROBOLINK_HEADER 0xA5
#define ROBOLINK_MAX_NODE_NUM 10

class RoboLink
{
public:
	typedef enum
	{
		cur_ctrl = 0,
		spd_ctrl,
		ang_ctrl,
		motor_fb,
		imu_fb,
		sysid_report,
		pid_set,
		motor_align,
		msg_type_num,
		msg_err,
		msg_pass
		
	}msg_type;
	static const uint8_t msg_len[msg_type_num];
	static RoboLink* node_list[ROBOLINK_MAX_NODE_NUM];
#pragma pack(1)	
	typedef union
	{
		uint8_t data[4];
		struct
		{
			float current;
		};
	}current_ctrl_dat;
	typedef union
	{
		uint8_t data[4];
		struct
		{
			float speed;
		};
	}speed_ctrl_dat;
	typedef union
	{
		uint8_t data[4];
		struct
		{
			float angle;
		};
	}angle_ctrl_dat;
	typedef union
	{
		uint8_t data[8];
		struct
		{
			float speed;
			float angle;
		};
	}motor_fb_dat;
	typedef union
	{
		uint8_t data[28];
		struct
		{
			float pitch;
			float roll;
			float yaw;
			float q[4];
		};
	}imu_fb_dat;
	typedef union
	{
		uint8_t data[40];
		struct
		{
			float kp_i;
			float ki_i;
			float kd_i;
			float i_max_i;
			float r_max_i;
			float kp_o;
			float ki_o;
			float kd_o;	
			float i_max_o;
			float r_max_o;
		};
	}pid_set_dat;
	
#pragma pack(0)		
	
	RoboLink(){}
	RoboLink(uint8_t sys_id_)
	{
		sys_id = sys_id_;
		node_list[sys_id] = this;
	}
	uint8_t sys_id = 0;
	
	current_ctrl_dat cur;
	speed_ctrl_dat spd;
	angle_ctrl_dat ang;
	motor_fb_dat motor_info;
	pid_set_dat pid_dat;
	imu_fb_dat imu_info;	
	uint8_t sum_calc(uint8_t* buf);
	bool frame_check(uint8_t* buf);
		
	msg_type up_port_handle(uint8_t* buf);
	msg_type dn_port_handle(uint8_t* buf);
	
	uint8_t pack_cur_ctrl(uint8_t* buf, float cur_);
	uint8_t pack_spd_ctrl(uint8_t* buf, float spd_);
	uint8_t pack_ang_ctrl(uint8_t* buf, float ang_);
	uint8_t pack_pid_set(uint8_t* buf, pid_set_dat pid_dat_);
	uint8_t pack_motor_info(uint8_t* buf, float ang, float spd);
	uint8_t pack_id_report(uint8_t* buf);
		
};
extern RoboLink local_node;
#endif
