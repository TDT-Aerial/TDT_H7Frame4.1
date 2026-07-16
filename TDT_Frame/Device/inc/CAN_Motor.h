#ifndef _CAN_MOTOR_H
#define _CAN_MOTOR_H

#include "board.h"
#include "CAN_Msg.h"
#include "Controller.h"
#include "OLED.h"
#include <stdio.h>
#include "filter.h"

typedef struct
{
	int16_t raw_encoder;
	int16_t raw_speed;
	float speed_dps;
	float speed_rpm;
	int64_t total_encoder;
	int16_t last_encoder;
	float angle_f;
	float total_angle_f;
	int16_t temperature;			
	int32_t trueCurrent;
	int32_t motor_round;			
}motor_base_data;

typedef enum
{
	motor_cur,
	motor_spd,
	motor_pos
}CAN_MotorCtrlMode;



class CAN_Motor : public CAN_RxMsg
{
public:
	static Graphics_Page motors_online_monitor;
	BinLable MotorOnlineLable = BinLable();
	static CAN_Motor* motorList[MAX_MOTOR_NUM];
	static uint8_t CANMotorNum;
	static void motorUpdate();
	static void motorDeforceHandler();
	uint16_t onforce_period_tim = MOTOR_ONFORCE_PERIOD;
	uint8_t onlineFlag = 0;
	float current;
	float speed;
	float position;
	float feedback_freq;
	CAN_MotorCtrlMode ctrlMod = motor_cur;
	void calc(uint8_t* data) override;
	
public:

	CAN_Motor(CAN_Port port_, uint32_t can_id_);
	void setAngleController(Controller* ctrl_){angleController = ctrl_;}
	void setSpeedController(Controller* ctrl_){speedController = ctrl_;}
	virtual void setPosition(float ang);
	virtual void setSpeed(float speed);
	virtual void setCurrent(float current_){this->ctrlMod = motor_cur; this->current = H7_ctrBoard.deforceFlag?0:current_;}
	virtual void deforceExcute()
	{
		if (this->angleController != NULL)
			this->angleController->reset();

		if (this->speedController != NULL)
			this->speedController->reset();

	}
	virtual void update(){}
	virtual void onforceExcute (){}
	virtual void offline_handler(){}

	Controller* angleController = NULL;
	Controller* speedController = NULL;
	
	
		
};

#pragma pack(1)
typedef union
{
	uint8_t data[8];
	struct
	{
		uint8_t type : 4; //0x00
		uint16_t pos : 14;
		uint8_t speed_dir : 1;
		uint16_t speed : 13;
		float torque;
	}feedback;
}norm_feedback;

typedef union
{
	uint8_t data[8];
	struct
	{
		uint8_t type:8;
		float torque;
	}cmd;
}norm_cmd;
#pragma pack()
class YPF_Motor : public CAN_Motor
{
public:
	float max_spd = 200;
	norm_cmd cmd;
	norm_feedback fb;
	int32_t round;
	float total_angle;
	float fb_position;
	float fb_speed;
	float fb_current;
	uint32_t cmd_id;
	YPF_Motor(CAN_Port port_, uint32_t can_id_) : CAN_Motor(port_, can_id_)
	{
		cmd_id = can_id_<<1|0x01;
	}
	void calc(uint8_t* data) override;
	void update() override;
	void deforceExcute() override;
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
	motor_base_data canInfo;
	const static uint16_t DJI_MotorCurrentLimit[3];
	const static uint16_t DJI_MotorSpeedLimit[3];
	const static uint16_t DJI_MotorTempLimit[3];
	const static uint32_t DJI_CtrlMsgID[3];
	static uint8_t DJI_Motor_Count;
	static float ctrl_tim[2][3];
	static float ctrl_freq[2][3];
	static bool DJI_CtrlFrameMask[2][3];
	static uint8_t currentData[2][3][8];//0:can1 1:can2 | 0:0x200 1:0x1fff 2:0x2ff|
	MotorKalmanFilter m_kf = MotorKalmanFilter(0,0,0.01,0.01,0.02,0.1);
	uint8_t first_recv = 1;

	uint16_t getCurrentLimit(){return DJI_MotorCurrentLimit[this->motorType];}
	uint16_t getSpeedLimit(){return DJI_MotorCurrentLimit[this->motorType];}
	static uint16_t getCurrentLimit(DJI_MotorType type){return DJI_MotorCurrentLimit[type];}
	static uint16_t getSpeedLimit(DJI_MotorType type){return DJI_MotorSpeedLimit[type];}
	uint8_t DJI_Motor_ID;
	DJI_MotorType motorType;
	DJI_Motor(CAN_Port port_, uint32_t can_id_, DJI_MotorType motorType_) : CAN_Motor(port_, can_id_) , motorType(motorType_)
	{
		DJI_Motor_Count++;
		DJI_Motor_ID = DJI_Motor_Count;
	}
	void calc(uint8_t* data) override;
	void update() override;
	void deforceExcute() override;
};

typedef enum
{
	LK_ShutDown = 0x80,
	LK_Run = 0x88,
	LK_Stop = 0x81,
	LK_Current = 0xA1,
	LK_Speed = 0xA2,
	LK_Postion = 0xA3
	
}LK_Mod;
class LK_Motor : public CAN_Motor
{
public:
	motor_base_data canInfo;
	LK_Mod cmd_mode;
	LK_Mod now_mode;
	uint8_t can_txBuf[8];
	
	LK_Motor(CAN_Port port_, uint32_t can_id_) : CAN_Motor(port_, can_id_)
	{
	}
	void cmd(LK_Mod mode, int16_t value)
	{
		cmd_mode = mode;
		can_txBuf[0] = (uint8_t)mode;
		can_txBuf[4] = (uint8_t)(value & 0xff);
		can_txBuf[5] = (uint8_t)(value >> 8);
		
	}
	void calc(uint8_t* data) override;
	void update() override;
	void onforceExcute () override;
	void deforceExcute () override;
	
};

#define P_MIN -12.5f
#define P_MAX 12.5f
#define V_MIN -280.0f
#define V_MAX 280.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -1.0f
#define T_MAX 1.0f

class DM_Motor : public CAN_Motor
{
public:
	 int float_to_uint(float x, float x_min, float x_max, int bits)
    {
        /// Converts a float to an unsigned int, given range and number of bits ///
        float span = x_max - x_min;
        float offset = x_min;
        return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
    }

    float uint_to_float(int x_int, float x_min, float x_max, int bits)
    {
        /// converts unsigned int to float, given range and number of bits ///
        float span = x_max - x_min;
        float offset = x_min;
        return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
    }
	void float_to_data(float val, uint8_t *data)
	{
		data[3] = *(((uint8_t*)(&val)) + 0);
		data[2] = *(((uint8_t*)(&val)) + 1);
		data[1] = *(((uint8_t*)(&val)) + 2);
		data[0] = *(((uint8_t*)(&val)) + 3);
	}
public:
	struct CanInfo
    {
        uint8_t masterId;
        uint8_t errCode;
        float pos_rad;
        float pos_dps;
		float pos_rad_overround;
		int32_t round;
        float vel_rads;
        float vel_dps;
        float toq_nm;   // ���Ť��
        float tMos_c;   // ������MOS��ƽ���¶�
        float tRotor_c; // ����ڲ���Ȧ��ƽ���¶�
        uint16_t offline_tim;
        uint8_t offline_flag;
    } canInfo;
	uint32_t sendID;
	uint8_t deforce_flag;
	DM_Motor(uint32_t can_id_, uint32_t masterID_, CAN_Port port_) : CAN_Motor(port_, masterID_), sendID(can_id_)
	{
	}
	uint8_t txData[8];
	void mitCtrl(float p_des, float v_des, float kp, float kd, float t_ff);
    void saveZero();
	void setPosition(float ang) override;
	void setSpeed(float speed) override;
	void setCurrent(float current_) override;
	void calc(uint8_t* data) override;
	void update() override;
	void onforceExcute () override;
	void deforceExcute () override;
	
};

#endif

