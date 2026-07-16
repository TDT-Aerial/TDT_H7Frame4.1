#include "CAN_Motor.h"
#include "PID_Controller.h"
#include "frame_can.h"
#include "RTOS_Task.h"
#include "AK_Motor.h"



CAN_Motor *CAN_Motor::motorList[MAX_MOTOR_NUM] = {NULL};
uint8_t CAN_Motor::CANMotorNum = 0;
Graphics_Page CAN_Motor::motors_online_monitor;


/// @brief constructor function of a motor
/// @param port_ can port used
/// @param can_id_ can id of the motor
CAN_Motor::CAN_Motor(CAN_Port port_, uint32_t can_id_) : CAN_RxMsg(port_, can_id_)
{

    // port = port_;
    // can_id = can_id_;
//    if (CANMotorNum == 0)
//    {
//        motorList = (CAN_Motor **)malloc(sizeof(CAN_Motor *)*64);
////		motorList = (CAN_Motor **)pvPortMalloc(sizeof(CAN_Motor *)*16);
//    }
//    else
//    {
//		CAN_Motor** tmp_motor_list = (CAN_Motor **)pvPortMalloc(sizeof(CAN_Motor *) * (CANMotorNum + 1)*64);
//		memcpy(tmp_motor_list, motorList, CANMotorNum);
//		vPortFree(motorList);
//		motorList = (CAN_Motor **)pvPortMalloc(sizeof(CAN_Motor *) * (CANMotorNum + 1)*64);
//		memcpy(motorList, tmp_motor_list,  CANMotorNum);
//		vPortFree(tmp_motor_list);
////        motorList = (CAN_Motor **)realloc(motorList, sizeof(CAN_Motor *) * (CANMotorNum + 1));
//    }
    motorList[CANMotorNum] = this;
//	MotorOnlineLable.o.x = CANMotorNum%4*4*8;
//	MotorOnlineLable.o.y = (CANMotorNum>>2)*16 + 16;
//	MotorOnlineLable.lable = (char*)malloc(5);
//	
//	switch (port_)
//	{
//		case CAN1:
//			sprintf(MotorOnlineLable.lable,"%3xA",can_id_);
//			break;
//		case CAN2:
//			sprintf(MotorOnlineLable.lable,"%3xB",can_id_);
//			break;
//		default:
//			sprintf(MotorOnlineLable.lable,"%3xC",can_id_);
//			break;
//		
//	}
//	
//	//MotorOnlineLable.lable = "1234";
//	MotorOnlineLable.lable_len = 4;
//	MotorOnlineLable.dataPtr = &this->onlineFlag;
//	motors_online_monitor.addGraphics(&MotorOnlineLable);
	//MotorOnlineLable = BinLable({CANMotorNum%4*4*8, (CANMotorNum>>2)*16 + 16},"0", &this->onlineFlag);
    CANMotorNum++;
}

/// @brief handle the can message recieved
/// @param data the buffer of the message
void CAN_Motor::calc(uint8_t *data)
{
  
}

/// @brief set target angle for the motor
/// @param ang target angle
void CAN_Motor::setPosition(float ang)
{
	this->position = ang;
	this->ctrlMod = motor_pos;
//    this->angleController->Calc(ang);
//    this->setSpeed(this->angleController->result);
}

/// @brief set target speed for the motor
/// @param speed target speed
void CAN_Motor::setSpeed(float speed)
{
	this->ctrlMod = motor_spd;
	this->speed = speed;
//    this->speedController->Calc(speed);
//    this->setCurrent(this->speedController->result);
}

void CAN_Motor::motorDeforceHandler()
{
	for (uint8_t i = 0; i < CANMotorNum; i++)
    {
		if (H7_ctrBoard.deforceFlag)
		{
			if (motorList[i]->angleController != NULL)
				motorList[i]->angleController->reset();
			if (motorList[i]->speedController != NULL)
				motorList[i]->speedController->reset();
			motorList[i]->deforceExcute();
			motorList[i]->onforce_period_tim = MOTOR_ONFORCE_PERIOD;
			
		}
		else
		{ 
			if (motorList[i]->onforce_period_tim == MOTOR_ONFORCE_PERIOD)
			{
				motorList[i]->onforce_period_tim = 0;
				motorList[i]->onforceExcute();
			}
			motorList[i]->onforce_period_tim++;
			
		}
	}
	
}
/// @brief update all the motors due to the list
void CAN_Motor::motorUpdate()
{
	
	
    for (uint8_t i = 0; i < CANMotorNum; i++)
    {
        // online check
		 motorList[i]->feedback_freq =  motorList[i]->recvFreq;
        if (sysTimer_getTimeUs() - motorList[i]->recvTime < MOTOR_OFFLINE_THRESHOLD)
        {
            motorList[i]->onlineFlag = 1;
        }
        else
        {
			motorList[i]->offline_handler();
            motorList[i]->onlineFlag = 0;
        }
        if (!H7_ctrBoard.deforceFlag)
        {			
			motorList[i]->update(); // excute the cmd
        }
		

        
    }		
	AK_Motor::motor_ring();
	
}


void Motor_Send(void const *arguments)
{
	while (1)
	{
		//Motor::sendCanMsg();
		CAN_Motor::motorUpdate();
		osDelay(1);
		CAN_Motor::motorDeforceHandler();
		osDelay(1);
	}
}
RTOS_Task MotorSendTask = RTOS_Task(Motor_Send, osPriorityRealtime, MOTOR_TASK_SIZE);
/// @brief information for the DJI motors
const uint16_t DJI_Motor::DJI_MotorCurrentLimit[3] = {10000, 16384, 30000};
const uint16_t DJI_Motor::DJI_MotorSpeedLimit[3] = {9500, 9158, 320};
const uint16_t DJI_Motor::DJI_MotorTempLimit[3] = {0, 125, 125};
const uint32_t DJI_Motor::DJI_CtrlMsgID[3] = {0x200, 0x1ff, 0x2ff};

uint8_t DJI_Motor::DJI_Motor_Count = 0;
uint8_t DJI_Motor::currentData[2][3][8];
float DJI_Motor::ctrl_tim[2][3] = {0,0,0,0,0,0};
float DJI_Motor::ctrl_freq[2][3] = {0,0,0,0,0,0};
bool DJI_Motor::DJI_CtrlFrameMask[2][3] = {0,0,0,0,0,0};

/// @brief handle can messages for DJI motors
/// @param data the buffer
void DJI_Motor::calc(uint8_t *data)
{
    canInfo.raw_encoder = (int16_t)((data[0] << 8) | (data[1]));
    canInfo.raw_speed = (int16_t)((data[2] << 8) | data[3]);
    canInfo.trueCurrent = (int16_t)((data[4] << 8) | (data[5]));
    canInfo.temperature = (int16_t)(data[6]);
    canInfo.angle_f = (float)canInfo.raw_encoder * 360 / 8191;

    // over round check
    if (this->canInfo.raw_encoder - this->canInfo.last_encoder > 4000)
    {
        this->canInfo.motor_round--;
    }
    if (this->canInfo.raw_encoder - this->canInfo.last_encoder < -4000)
    {
        this->canInfo.motor_round++;
    }
	this->canInfo.total_encoder = this->canInfo.motor_round * 8191 + this->canInfo.raw_encoder;
	if (first_recv)
	{
		first_recv = 0;
		m_kf.x_hat[0] = m_kf.encoderValueToAngle(this->canInfo.total_encoder);
		m_kf.x_hat[1] = m_kf.speedToRadPerSec(canInfo.raw_speed);
		return;
	}
    
//	this->m_kf.filterStep(this->canInfo.total_encoder, canInfo.raw_speed);
//	this->canInfo.total_angle_f = this->m_kf.getFilteredAngle()*180/3.14;
//	this->canInfo.speed_dps = this->m_kf.getFilteredSpeed()*180/3.14;
//   
//	this->canInfo.speed_rpm = this->m_kf.getFilteredSpeed()/TWO_PI*60;
	this->canInfo.speed_rpm  = (float)this->canInfo.raw_speed;
	this->canInfo.speed_dps = (float)this->canInfo.raw_speed*6;
	this->canInfo.total_angle_f = (float)this->canInfo.total_encoder * 360 / 8191;
    this->canInfo.last_encoder = this->canInfo.raw_encoder;
}

/// @brief update for DJI motors
void DJI_Motor::update()
{
    //insert the current into the buffer
	int16_t tmp_current;
	switch (this->ctrlMod)
	{
		case motor_pos:
			if (this->angleController != NULL)	//NULL pointer protect
				this->speed = this->angleController->Calc(position);
		case motor_spd:
			if (this->speedController != NULL)
				this->current = this->speedController->Calc(speed);
		case motor_cur:
			tmp_current = (int16_t)this->current;
			break;
	}
	
    
    if (this->can_id < 0x205)
    {
		DJI_Motor::DJI_CtrlFrameMask[canPort][0] = 1;
        DJI_Motor::currentData[canPort][0][(can_id - 0x201)*2] = (uint8_t)(tmp_current >> 8);
        DJI_Motor::currentData[canPort][0][(can_id - 0x201)*2+1] = (uint8_t)(tmp_current & 0xFF);
    }
    else if (this->can_id < 0x209)
    {
		DJI_Motor::DJI_CtrlFrameMask[canPort][1] = 1;
        DJI_Motor::currentData[canPort][1][(can_id - 0x205)*2] = (uint8_t)(tmp_current >> 8);
        DJI_Motor::currentData[canPort][1][(can_id - 0x205)*2+1] = (uint8_t)(tmp_current & 0xFF);
    }
    else if (this->can_id < 0x20C)
    {
		DJI_Motor::DJI_CtrlFrameMask[canPort][2] = 1;
        DJI_Motor::currentData[canPort][2][(can_id - 0x209)*2] = (uint8_t)(tmp_current >> 8);
        DJI_Motor::currentData[canPort][2][(can_id - 0x201)*2+1] = (uint8_t)(tmp_current & 0xFF);
    }
    if (this->DJI_Motor_ID == DJI_Motor::DJI_Motor_Count)   //if this is the last motor, then send all of the messages
    {
        for (uint8_t can_index = 0; can_index < 2; can_index++)
        {
            for (uint8_t id_index = 0; id_index < 3; id_index++)
            {
				if (DJI_Motor::DJI_CtrlFrameMask[can_index][id_index])
				{
					DJI_Motor::ctrl_freq[can_index][id_index] = 1/(sysTimer_getTimeS()- DJI_Motor::ctrl_tim[can_index][id_index]);
					DJI_Motor::ctrl_tim[can_index][id_index] = sysTimer_getTimeS();
					canTx(DJI_Motor::currentData[can_index][id_index],
						  can_index == 0 ? &hfdcan1 : &hfdcan2,
						  DJI_Motor::DJI_CtrlMsgID[id_index]);
				}
            }
        }
    }
}

void DJI_Motor::deforceExcute()
{
	//insert the current into the buffer
    int16_t tmp_current = 0;
	if (this->can_id < 0x205)
    {
		DJI_Motor::DJI_CtrlFrameMask[canPort][0] = 1;
        DJI_Motor::currentData[canPort][0][(can_id - 0x201)*2] = (uint8_t)(tmp_current >> 8);
        DJI_Motor::currentData[canPort][0][(can_id - 0x201)*2+1] = (uint8_t)(tmp_current & 0xFF);
    }
    else if (this->can_id < 0x209)
    {
		DJI_Motor::DJI_CtrlFrameMask[canPort][1] = 1;
        DJI_Motor::currentData[canPort][1][(can_id - 0x205)*2] = (uint8_t)(tmp_current >> 8);
        DJI_Motor::currentData[canPort][1][(can_id - 0x205)*2+1] = (uint8_t)(tmp_current & 0xFF);
    }
    else if (this->can_id < 0x20C)
    {
		DJI_Motor::DJI_CtrlFrameMask[canPort][2] = 1;
        DJI_Motor::currentData[canPort][2][(can_id - 0x209)*2] = (uint8_t)(tmp_current >> 8);
        DJI_Motor::currentData[canPort][2][(can_id - 0x201)*2+1] = (uint8_t)(tmp_current & 0xFF);
    }
    if (this->DJI_Motor_ID == DJI_Motor::DJI_Motor_Count)   //if this is the last motor, then send all of the messages
    {
        for (uint8_t can_index = 0; can_index < 2; can_index++)
        {
            for (uint8_t id_index = 0; id_index < 3; id_index++)
            {
               if (DJI_Motor::DJI_CtrlFrameMask[can_index][id_index])
				{
					DJI_Motor::ctrl_freq[can_index][id_index] = 1/(sysTimer_getTimeS()- DJI_Motor::ctrl_tim[can_index][id_index]);
					DJI_Motor::ctrl_tim[can_index][id_index] = sysTimer_getTimeS();
					canTx(DJI_Motor::currentData[can_index][id_index],
						  can_index == 0 ? &hfdcan1 : &hfdcan2,
						  DJI_Motor::DJI_CtrlMsgID[id_index]);
				}
            }
        }
    }
}
void LK_Motor::onforceExcute ()
{
	this->cmd(LK_Run,0x0000);
	canTx(this->can_txBuf, this->canPort == CAN1?&hfdcan1 : &hfdcan2, this->can_id);
	
}
void LK_Motor::deforceExcute ()
{
	this->cmd(LK_Stop,0x0000);
	canTx(this->can_txBuf, this->canPort == CAN1?&hfdcan1 : &hfdcan2, this->can_id);
}

void LK_Motor::update()
{
	canTx(this->can_txBuf, this->canPort == CAN1?&hfdcan1 : &hfdcan2, this->can_id);
}
void LK_Motor::calc(uint8_t *data)
{
	this->now_mode = (LK_Mod)data[0];
	this->canInfo.temperature = data[1];
	this->canInfo.raw_encoder = (int16_t)(data[7]<<8 | data[6]);
	this->canInfo.raw_speed = (int16_t)(data[5]<<8 | data[4]);
	this->canInfo.trueCurrent = (int16_t)(data[3]<<8 | data[2]);
}
void DM_Motor::onforceExcute ()
{
	for (uint8_t i = 0; i < 7; i++)
    {
       txData[i] = 0xff;
    }
    txData[7] = 0xfc;
	deforce_flag = 0;
	canTx(this->txData, this->canPort == CAN1?&hfdcan1 : &hfdcan2, this->sendID);
	
}
void DM_Motor::deforceExcute ()
{
	for (uint8_t i = 0; i < 7; i++)
    {
        txData[i] = 0xff;
    }
    txData[7] = 0xfd;
	deforce_flag = 1;
	canTx(this->txData, this->canPort == CAN1?&hfdcan1 : &hfdcan2, this->sendID);
}
void DM_Motor::setPosition(float ang)
{
	this->angleController->Calc(ang);
	this->setSpeed(this->angleController->result);
}
void DM_Motor::setSpeed(float speed)
{
	this->speedController->Calc(speed);
    this->setCurrent(this->speedController->result);
}
void DM_Motor::setCurrent(float current_) 
{
	this->current = current_;
	mitCtrl(0,0,0,0,this->current);
	if (deforce_flag == 0)
		canTx(this->txData, this->canPort == CAN1?&hfdcan1 : &hfdcan2, this->sendID);
}
void DM_Motor::update()
{
//	switch (this->ctrlMod)
//	{
//		case motor_pos:
//			this->speed = this->angleController->Calc(position);
//		case motor_spd:
//			this->current = this->speedController->Calc(speed);
//		case motor_cur:
//			mitCtrl(0,0,0,0,this->current);
//			break;
//	}
//	canTx(this->txData, this->canPort == CAN1?&hfdcan1 : &hfdcan2, this->sendID);
}
uint8_t dm_data[8];
void DM_Motor::calc(uint8_t *data)
{
	memcpy(dm_data,data,8);
	canInfo.masterId = (data[0]) & 0x0F;
    canInfo.errCode = (data[0]) >> 4;
	float pos_rad_tmp = uint_to_float(int((data[1] << 8) | data[2]), P_MIN, P_MAX, 16);         // (-12.5,12.5)
    if (canInfo.pos_rad - pos_rad_tmp < (P_MIN-P_MAX)/2)
	{
		canInfo.round++;
	}
	if (canInfo.pos_rad - pos_rad_tmp > (P_MAX-P_MIN)/2)
	{
		canInfo.round--;
	}
	
	
	canInfo.pos_rad = pos_rad_tmp;
	canInfo.pos_rad_overround = pos_rad_tmp+canInfo.round*(P_MAX-P_MIN);
    canInfo.vel_rads = uint_to_float(int((data[3] << 4) | (data[4] >> 4)), V_MIN, V_MAX, 12); // (-45.0,45.0)
    canInfo.toq_nm = uint_to_float(int(((data[4] & 0xF) << 8) | data[5]), T_MIN, T_MAX, 12);  // (-18.0,18.0)
    canInfo.tMos_c = (float)(data[6]);
    canInfo.tRotor_c = (float)(data[7]);
    
    canInfo.pos_dps = canInfo.pos_rad*57.295779513;
    canInfo.vel_dps = canInfo.vel_rads*57.295779513;
    
  
}


void DM_Motor::saveZero()
{
	for (uint8_t i = 0; i < 7; i++)
    {
        txData[i] = 0xff;
    }
    txData[7] = 0xfe;
}

void DM_Motor::mitCtrl(float p_des, float v_des, float kp, float kd, float t_ff)
{
	uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
    pos_tmp = float_to_uint(p_des, P_MIN, P_MAX, 16);
    vel_tmp = float_to_uint(v_des, V_MIN, V_MAX, 12);
    kp_tmp = float_to_uint(kp, KP_MIN, KP_MAX, 12);
    kd_tmp = float_to_uint(kd, KD_MIN, KD_MAX, 12);
    tor_tmp = float_to_uint(t_ff, T_MIN, T_MAX, 12);

    
    txData[0] = (pos_tmp >> 8);
    txData[1] = pos_tmp;
    txData[2] = (vel_tmp >> 4);
    txData[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
    txData[4] = kp_tmp;
    txData[5] = (kd_tmp >> 4);
    txData[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
    txData[7] = tor_tmp;
}


void YPF_Motor::calc(uint8_t* data)
{
	memcpy(fb.data,data,8);
	if (fb.feedback.type == 0)
	{
		float tmp = fb.feedback.pos* (360.0f / 16383.0f);
		if (tmp - this->fb_position > 300)
		{
			this->round--;
		}
		else if (tmp - this->fb_position < -300)
		{
			this->round++;
		}
		this->fb_position = tmp;
		this->total_angle = tmp + this->round*360;
		this->fb_speed = (fb.feedback.speed_dir?1:-1)*(float)(fb.feedback.speed)*max_spd/8191;
		this->fb_current = fb.feedback.torque;
	}
}
void YPF_Motor::deforceExcute()
{
	this->cmd.cmd.type = 0;
	this->cmd.cmd.torque = 0;
	can_send(this->canPort == CAN1?&hfdcan1 : &hfdcan2, cmd_id, cmd.data, 8);
	//canTx(cmd.data, this->canPort == CAN1?&hfdcan1 : &hfdcan2, this->can_id);
	
}
void YPF_Motor::update()
{
	
	switch (this->ctrlMod)
	{
		case motor_pos:
			if (this->angleController != NULL)	//NULL pointer protect
				this->speed = this->angleController->Calc(position);
		case motor_spd:
			if (this->speedController != NULL)
				this->current = this->speedController->Calc(speed);
		case motor_cur:
			
			break;
	}
	this->cmd.cmd.type = 0;
	this->cmd.cmd.torque = this->current;
	can_send(this->canPort == CAN1?&hfdcan1 : &hfdcan2, cmd_id, cmd.data, 8);
}