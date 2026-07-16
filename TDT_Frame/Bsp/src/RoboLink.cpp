#include "RoboLink.h"

RoboLink local_node;
const uint8_t RoboLink::msg_len[msg_type_num] = {4,4,4,8,28,0,40,0};
RoboLink* RoboLink::node_list[ROBOLINK_MAX_NODE_NUM] = {0};
uint8_t RoboLink::sum_calc(uint8_t* buf)
{
	uint8_t len = buf[1];
	uint8_t sum = 0;
	for (uint8_t i = 0; i < len+4; i++)
	{
		sum = (sum + buf[i])&0xFF;
	}
	return sum;
}

bool RoboLink::frame_check(uint8_t* buf)
{
	if (buf[0] != ROBOLINK_HEADER)
	{
		return 0;
	}
	if (buf[buf[1] + 4] != sum_calc(buf))
	{
		return 0;
	}
	
	return 1;
	
}

RoboLink::msg_type RoboLink::up_port_handle(uint8_t* buf)
{
	if (frame_check(buf) == 0)
	{
		return msg_err;
	}
	msg_type msg_id = (msg_type)buf[2];
	if (buf[1] != msg_len[buf[2]])
	{
		return msg_err;
	}
	if (buf[3] == sys_id)
	{
		
		switch (msg_id)
		{
		case cur_ctrl:
			memcpy(cur.data, buf + 4, buf[1]);
			break;
		case spd_ctrl:
			memcpy(spd.data, buf + 4, buf[1]);
			break;
		case ang_ctrl:
			memcpy(ang.data, buf + 4, buf[1]);
			break;
		case motor_align:
			break;
		case pid_set:
			memcpy(pid_dat.data, buf + 4, buf[1]);
			break;
		default:
			break;
		}
	}
	else
	{
		return msg_pass;
	}
	return msg_id;
}

RoboLink::msg_type RoboLink::dn_port_handle(uint8_t* buf)
{
	if (frame_check(buf) == 0)
	{
		return msg_err;
	}
	msg_type msg_id = (msg_type)buf[2];
	if (buf[1] != msg_len[buf[2]])
	{
		return msg_err;
	}
	if (buf[2] == sysid_report)
	{
		sys_id = buf[3]+1;
	}
	else
	{
		if (RoboLink::node_list[buf[3]] != NULL)
		{
			switch (msg_id)
			{
			case imu_fb:
				memcpy(node_list[buf[3]]->imu_info.data, buf + 4, buf[1]);
				break;
			case motor_fb:
				memcpy(RoboLink::node_list[buf[3]]->motor_info.data, buf + 4, buf[1]);
				break;
			default:
				break;
			}
		}
		return msg_pass;
	}
	return msg_id;
}

uint8_t RoboLink::pack_cur_ctrl(uint8_t* buf, float cur_)
{
	buf[0] = ROBOLINK_HEADER;
	buf[1] = msg_len[cur_ctrl];
	buf[2] = cur_ctrl;
	buf[3] = sys_id;
	cur.current = cur_;
	memcpy(buf + 4, cur.data, msg_len[cur_ctrl]);
	buf[4 + msg_len[cur_ctrl]] = sum_calc(buf);
	return 5 + buf[1];
}
uint8_t RoboLink::pack_spd_ctrl(uint8_t* buf, float spd_)
{
	buf[0] = ROBOLINK_HEADER;
	buf[1] = msg_len[spd_ctrl];
	buf[2] = spd_ctrl;
	buf[3] = sys_id;
	spd.speed = spd_;
	memcpy(buf + 4, spd.data, msg_len[spd_ctrl]);
	buf[4 + msg_len[spd_ctrl]] = sum_calc(buf);
	return 5 + buf[1];
}
uint8_t RoboLink::pack_ang_ctrl(uint8_t* buf, float ang_)
{
	buf[0] = ROBOLINK_HEADER;
	buf[1] = msg_len[ang_ctrl];
	buf[2] = ang_ctrl;
	buf[3] = sys_id;
	ang.angle = ang_;
	memcpy(buf + 4, ang.data, msg_len[ang_ctrl]);
	buf[4 + msg_len[ang_ctrl]] = sum_calc(buf);
	return 5 + buf[1];
}
uint8_t RoboLink::pack_pid_set(uint8_t* buf, RoboLink::pid_set_dat pid_dat_)
{
	buf[0] = ROBOLINK_HEADER;
	buf[1] = msg_len[pid_set];
	buf[2] = pid_set;
	buf[3] = sys_id;
	pid_dat = pid_dat_;
	memcpy(buf + 4, pid_dat.data, msg_len[pid_set]);
	buf[4 + msg_len[pid_set]] = sum_calc(buf);
	return 5 + buf[1];
}
uint8_t RoboLink::pack_motor_info(uint8_t* buf, float ang, float spd)
{
	buf[0] = ROBOLINK_HEADER;
	buf[1] = msg_len[motor_fb];
	buf[2] = motor_fb;
	buf[3] = sys_id;
	motor_info.angle = ang;
	motor_info.speed = spd;
	memcpy(buf + 4, motor_info.data, msg_len[motor_fb]);
	buf[4 + msg_len[motor_fb]] = sum_calc(buf);
	return 5 + buf[1];
}
uint8_t RoboLink::pack_id_report(uint8_t* buf)
{
	buf[0] = ROBOLINK_HEADER;
	buf[1] = msg_len[sysid_report];
	buf[2] = sysid_report;
	buf[3] = sys_id;
	buf[4 + msg_len[sysid_report]] = sum_calc(buf);
	return 5 + buf[1];
}