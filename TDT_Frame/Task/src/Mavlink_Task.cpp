#include "Mavlink_Task.h"


//mav_port board_mav = mav_port();

void Mavlink_RecvTaskEntry(void const* arguments)
{
	//board_mav.SerialPort_Begin();
	while(1)
	{
		//board_mav.SerialPort_Wait();
	}
}

void Mavlink_SendTaskEntry(void const* arguments)
{
	osDelay(10);
	while(1)
	{
		//board_mav.msg_Send();
		osDelay(1);
	}
}

void mav_port::msg_Send()
{
	if (sysTimer_getTimeS() - this->last_hb_tim >= 1)
	{
		this->last_hb_tim = sysTimer_getTimeS();
		this->msg_SendHeartBeat();
		return;
	}
	if (sysTimer_getTimeS() - this->last_req_tim >= 1)
	{
		this->last_req_tim = sysTimer_getTimeS();
		this->msg_Request();
		return;
	}
}

void mav_port::msg_SendHeartBeat()
{
	mavlink_msg_heartbeat_pack(1, 0, &msg, type, autopilot_type, system_mode, custom_mode, system_state);
	uint16_t len = mavlink_msg_to_send_buffer(send_buf, &msg);
	//this->SerialPort_Send_Len(len);
	this->SerialPort_Send_Buf(send_buf, len);
}

void mav_port::msg_Request()
{
const int  maxStreams = 1;
  const uint8_t MAVStreams[2] = {MAV_DATA_STREAM_ALL, MAV_DATA_STREAM_EXTRA1};
  const uint16_t MAVRates[2] = {0x05,0x05};
    
  for (int i=0; i < maxStreams; i++) {
    /*
     * mavlink_msg_request_data_stream_pack(system_id, component_id, 
     *    &msg, 
     *    target_system, target_component, 
     *    MAV_DATA_STREAM_POSITION, 10000000, 1);
     *    
     * mavlink_msg_request_data_stream_pack(uint8_t system_id, uint8_t component_id, 
     *    mavlink_message_t* msg,
     *    uint8_t target_system, uint8_t target_component, uint8_t req_stream_id, 
     *    uint16_t req_message_rate, uint8_t start_stop)
     * 
     */
    mavlink_msg_request_data_stream_pack(1, 200, &msg, 0, 0, MAVStreams[i], MAVRates[i], 1);
    uint16_t len = mavlink_msg_to_send_buffer(send_buf, &msg);
    //this->SerialPort_Send_Len(len);
	this->SerialPort_Send_Buf(send_buf, len);
	osDelay(1);
  }
}

uint64_t heart_beat_cnt = 0;
void mav_port::SerialPort_Handler(uint8_t* data, uint16_t len)
{
	for (uint16_t i = 0; i < len; i++)
	{
		mavlink_parse_char(MAVLINK_COMM_0, data[i], &this->recv_msg, &this->status);
	}
	switch (this->recv_msg.msgid)
	{
		case MAVLINK_MSG_ID_HEARTBEAT:
			heart_beat_cnt++;
			break;
		case MAVLINK_MSG_ID_ATTITUDE:
			mavlink_msg_attitude_decode(&recv_msg, &attitude);
			break;
		default:
			
			break;
	}
}