#ifndef _ROBOLINK_PORT_H
#define _ROBOLINK_PORT_H

#include "board.h"
#include "RoboLink.h"
#include "SerialPort.h"

#define ROBOLINK_MAX_RECV_LEN 50

void robolink_dat_recv_task(void const* argument);
extern uint8_t robolink_recv_buf[ROBOLINK_MAX_RECV_LEN];
extern uint8_t robolink_send_buf[ROBOLINK_MAX_RECV_LEN];
class robolink_port : public SerialPort
{

    
   
public:
    robolink_port() : SerialPort(
	{921600,&huart1,robolink_recv_buf,
    robolink_send_buf,ROBOLINK_MAX_RECV_LEN,
	ROBOLINK_MAX_RECV_LEN,{0,0,0}}
	, robolink_dat_recv_task)
	{
		
		
	};
	RoboLink master_node;
//    void SerialPort_Handler(uint8_t* data, uint16_t len) override;
//	void SerialPort_Send() override;
	
};

class robo_motor : public RoboLink
{
public:
	robo_motor(uint8_t sys_id_) : RoboLink(sys_id_){}
	void set_current(float cur);
	void set_speed(float spd);
	void set_angle(float ang);
	void set_pid();
};

#endif
