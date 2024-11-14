#ifndef _CAN_MOTOR_H
#define _CAN_MOTOR_H

#include "board.h"
#include "CAN_Msg.h"
#include "Controller.h"

typedef struct
{
	int16_t raw_encoder;
	int16_t raw_speed;
	int64_t total_encoder;
	int16_t last_encoder;
	float angle_f;
	float total_angle_f;
	int16_t temperature;			
	int32_t trueCurrent;
	int32_t motor_round;			
}motor_base_data;


class Motor_CanMsg : public CAN_RxMsg
{
public:
	motor_base_data canInfo;

public:
	Motor_CanMsg(CAN_Port port_, uint32_t can_id) : CAN_RxMsg (port_, can_id)
	{this->canInfo.motor_round = 0;}
	void calc(uint8_t* data) override;

};



class CAN_Motor
{
public:
	static CAN_Motor** motorList;
	static uint8_t CANMotorNum;
	static void motorUpdate();
	CAN_Port port;
	uint32_t can_id;
	uint8_t onlineFlag = 0;
	float current;
	
public:

	CAN_Motor(CAN_Port port_, uint32_t can_id_);
	void setAngleController(Controller* ctrl_){angleController = ctrl_;}
	void setSpeedController(Controller* ctrl_){speedController = ctrl_;}
	virtual void setPosition(float ang);
	virtual void setSpeed(float speed);
	virtual void setCurrent(float current_){this->current = H7_ctrBoard.deforceFlag?0:current_;}
	virtual void deforceExcute()
	{
		if (this->angleController != NULL)
			this->angleController->reset();

		if (this->speedController != NULL)
			this->speedController->reset();
//		this->angleController->reset();
//		this->speedController->reset();
	}
	virtual void update(){}

	Controller* angleController = NULL;
	Controller* speedController = NULL;
	Motor_CanMsg* motorCanRx = NULL;
	
		
};

class DJI_MotorCanMsg : public Motor_CanMsg
{

public:
	DJI_MotorCanMsg(CAN_Port port_, uint32_t can_id) : Motor_CanMsg(port_, can_id){};
	void calc(uint8_t* data) override;
};

typedef enum
{
	DJI_M2006,
	DJI_M3508,
	DJI_GM6020
}DJI_MotorType;


class DJI_Motor : public CAN_Motor
{
public:
	const static uint16_t DJI_MotorCurrentLimit[3];
	const static uint16_t DJI_MotorSpeedLimit[3];
	const static uint16_t DJI_MotorTempLimit[3];
	const static uint32_t DJI_CtrlMsgID[3];
	static uint8_t DJI_Motor_Count;


	static uint8_t currentData[2][3][8];//0:can1 1:can2 | 0:0x200 1:0x1fff 2:0x2ff|


	uint16_t getCurrentLimit(){return DJI_MotorCurrentLimit[this->motorType];}
	uint16_t getSpeedLimit(){return DJI_MotorCurrentLimit[this->motorType];}
	uint8_t DJI_Motor_ID;
	DJI_MotorType motorType;
	DJI_Motor(CAN_Port port_, uint32_t can_id_, DJI_MotorType motorType_) : CAN_Motor(port_, can_id_) , motorType(motorType_)
	{
		this->motorCanRx = new DJI_MotorCanMsg(port_, can_id_);
		DJI_Motor_Count++;
		DJI_Motor_ID = DJI_Motor_Count;
	}


	void update() override;
};

#endif

