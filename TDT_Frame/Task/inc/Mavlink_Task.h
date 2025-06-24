#ifndef _MAVLINK_TASK_H
#define _MAVLINK_TASK_H


#include "board.h"
#include "RTOS_Task.h"
#include "SerialPort.h"

#define MAV_SEND_TASK_SIZE 512


void Mavlink_RecvTaskEntry(void const* arguments);
void Mavlink_SendTaskEntry(void const* arguments);
class mav_port : public SerialPort
{
private:
    int sysid = 2;                   ///< ID 20 for this airplane. 1 PX, 255 ground station
	int compid = 200;                ///< The component sending the message
	int type = MAV_TYPE_QUADROTOR;   ///< This system is an airplane / fixed wing

	// Define the system type, in this case an airplane -> on-board controller
	uint8_t system_type = MAV_TYPE_GENERIC;
	uint8_t autopilot_type = MAV_AUTOPILOT_INVALID;

	uint8_t system_mode = MAV_MODE_PREFLIGHT; ///< Booting up
	uint32_t custom_mode = 0;                 ///< Custom mode, can be defined by user/adopter
	uint8_t system_state = MAV_STATE_STANDBY; ///< System ready for flight

    uint8_t recv_buf[MAVLINK_MAX_PACKET_LEN];
	uint8_t send_buf[MAVLINK_MAX_PACKET_LEN];
	
	mavlink_message_t msg;
	mavlink_status_t status;

	mavlink_message_t recv_msg;
	mavlink_status_t recv_status;
	mavlink_attitude_t attitude;

	float last_hb_tim = 0;
	float last_req_tim = 0;

public:
    mav_port() : SerialPort(
	{57600,&huart1,this->recv_buf,
    this->send_buf,MAVLINK_MAX_EXTENDED_PACKET_LEN,
	MAVLINK_MAX_EXTENDED_PACKET_LEN,{0,0,0}}
	, Mavlink_RecvTaskEntry)
	{
		
		//this->serialPort_uartId = USBID_IN_FEATURE_LIST;			
	};
	RTOS_Task mav_send_task =  RTOS_Task(Mavlink_SendTaskEntry, osPriorityRealtime, MAV_SEND_TASK_SIZE);
    void SerialPort_Handler(uint8_t* data, uint16_t len) override;
	void SerialPort_Send() override{};
	void msg_Send();
	void msg_Request();
	void msg_SendHeartBeat();
	
};


#endif
