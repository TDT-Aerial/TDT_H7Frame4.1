#include "AK_Motor.h"
#include "frame_can.h"
HashTable<uint8_t, AK_RxMsg*, AK_MSG_NUM> AK_RxMsg::AK_msg_hash1;
HashTable<uint8_t, AK_RxMsg*, AK_MSG_NUM> AK_RxMsg::AK_msg_hash2;
HashTable<uint8_t, AK_RxMsg*, AK_MSG_NUM> AK_RxMsg::AK_msg_hash3;
AK_Motor* AK_Motor::AK_Motor_list[AK_MSG_NUM];
uint8_t AK_Motor::AK_Motor_Num = 0;



AK_RxMsg::AK_RxMsg(CAN_Port canPort_, uint8_t AK_id_)
{
	this->canPort = canPort_;
	this->AK_id = AK_id_;
	
	switch (canPort_)
	{
		case CAN1:
			AK_msg_hash1.insert(AK_id_, this);
			break;
		case CAN2:
			AK_msg_hash2.insert(AK_id_, this);
			break;
		case CAN3:
			AK_msg_hash3.insert(AK_id_, this);
			break;
		
	}
	
}

void AK_RxMsg::AK_Msg_Handler(uint32_t std_id, CAN_Port port_, uint8_t* data)
{
	
	AK_RxMsg* TMP_PTR;
	uint8_t id = std_id&0xff;
	
	switch (port_)
	{
		case CAN1:
			TMP_PTR = AK_RxMsg::AK_msg_hash1.find(id);
			break;
		case CAN2:
			TMP_PTR = AK_RxMsg::AK_msg_hash2.find(id);
			break;
		case CAN3:
			TMP_PTR = AK_RxMsg::AK_msg_hash3.find(id);
			break;
		
	}
	if (TMP_PTR != NULL)
	{
		TMP_PTR->recvFreq = 1/(sysTimer_getHalTimeS() - TMP_PTR->recvTime_f);
		TMP_PTR->recvTime_f = sysTimer_getHalTimeS();
		TMP_PTR->recvTime = sysTimer_getTimeUs();
		TMP_PTR->calc(std_id, data);
	}

}

void AK_Motor::calc(uint32_t raw_id, uint8_t* data)
{
	int16_t pos_raw = (data[0]<<8) | (data[1]);
	int16_t spd_raw = (data[2]<<8) | (data[3]);
	int16_t cur_raw = (data[4]<<8) | (data[5]);
	float pos_tmp = (float)pos_raw*0.1f;
	if (pos_tmp > this->zero_position)
	{
		pos_tmp -= this->zero_position;
	}
	else
	{
		pos_tmp += 360 - this->zero_position;
	}
	this->status.position = pos_tmp;
	this->status.speed = (float)spd_raw*10.0f;
	this->status.current = (float)cur_raw*0.01f;
	this->status.temperature = data[6];
	this->status.error_code = (mc_fault_code)data[7];
	this->status.run_mod = (CAN_PACKET_ID)(raw_id>>8);
	
	if (this->over_round_if)
	{
		if (this->status.position - this->status.last_position > 0.5f*AK_MOTOR_POSITION_ROUND)
		{
			this->status.round_cnt--;
		}
		else if (this->status.position - this->status.last_position < -0.5f*AK_MOTOR_POSITION_ROUND)
		{
			this->status.round_cnt++;
		}
		this->status.last_position = this->status.position;
		this->status.position_overround = this->status.position + this->status.round_cnt*AK_MOTOR_POSITION_ROUND;
		
	}
	else
	{
		this->status.position_overround = this->status.position;
	}
	
}
void AK_Motor::cmd_cur(float cur)
{
	int32_t send_index = 0;
    uint8_t buffer[4] = {0};
	
	cur = LIMIT_MIN_MAX(cur, -60000, 60000);
	int32_t cur_int = (int)cur;
	buffer_append_int32(buffer, cur_int, &send_index);
	uint32_t can_id = ((uint32_t)CAN_PACKET_SET_CURRENT << 8) | AK_id;
	switch (this->canPort)
	{
		case CAN1:
			can_ext_send(&hfdcan1, 0, can_id, buffer, 4); 
			break;
		case CAN2:
			can_ext_send(&hfdcan2, 0, can_id, buffer, 4); 
			break;
		case CAN3:
			can_ext_send(&hfdcan3, 0, can_id, buffer, 4); 
			break;		
	}
}
void AK_Motor::cmd_rpm(float rpm)
{
	int32_t send_index = 0;
    uint8_t buffer[4] = {0};
    
    // 限制速度范围
    if (rpm > 100000.0f) rpm = 100000.0f;
    if (rpm < -100000.0f) rpm = -100000.0f;
	
	int32_t rpm_int = (int)(rpm);
	
    buffer_append_int32(buffer, rpm_int, &send_index);
    uint32_t can_id = ((uint32_t)CAN_PACKET_SET_RPM << 8) | AK_id;	
//	can_ext_send(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint32_t ext_id, uint8_t *data, uint32_t len)
	
	switch (this->canPort)
	{
		case CAN1:
			can_ext_send(&hfdcan1, 0, can_id, buffer, 4); 
			break;
		case CAN2:
			can_ext_send(&hfdcan2, 0, can_id, buffer, 4); 
			break;
		case CAN3:
			can_ext_send(&hfdcan3, 0, can_id, buffer, 4); 
			break;
		
	}
	
}

void AK_Motor::cmd_pos(float pos)
{
	int32_t send_index = 0;
    uint8_t buffer[4] = {0};
    
    // 限制位置范围
    if (pos > 36000) pos = 36000;
    if (pos < -36000) pos = -36000;
    
    // 转换为协议规定的整数值
    int32_t pos_int = (int32_t)(pos * 10000);
    buffer_append_int32(buffer, pos_int, &send_index);
    
    // 构造CAN ID: [28-8]位=控制模式(4), [7-0]位=电机ID
    uint32_t can_id = ((uint32_t)CAN_PACKET_SET_POS << 8) | AK_id;
    
    switch (this->canPort)
	{
		case CAN1:
			can_ext_send(&hfdcan1, 0, can_id, buffer, 4); 
			break;
		case CAN2:
			can_ext_send(&hfdcan2, 0, can_id, buffer, 4); 
			break;
		case CAN3:
			can_ext_send(&hfdcan3, 0, can_id, buffer, 4); 
			break;		
	}
}

void AK_Motor::cmd_set_orgin()
{
	//set_orgin();
	uint8_t buffer[1] = {1}; 
    
    uint32_t can_id = ((uint32_t)CAN_PACKET_SET_ORIGIN_HERE << 8) | AK_id;
	switch (this->canPort)
	{
		case CAN1:
			can_ext_send(&hfdcan1, 0, can_id, buffer, 4); 
			break;
		case CAN2:
			can_ext_send(&hfdcan2, 0, can_id, buffer, 4); 
			break;
		case CAN3:
			can_ext_send(&hfdcan3, 0, can_id, buffer, 4); 
			break;		
	}
}
void AK_Motor::set_orgin()
{
	this->set_orgin_flag = 0x08;
	this->status.round_cnt = 0;
	this->zero_position = this->status.position;
	this->status.position = 0;
	this->status.position_overround = 0;
}
void AK_Motor::motor_ring()
{
	for (uint8_t i = 0; i < AK_Motor::AK_Motor_Num; i++)
	{
		AK_Motor::AK_Motor_list[i]->update();
	}
}

void AK_Motor::update(void)
{
	if (sysTimer_getHalTimeS() - this->recvTime_f > AK_TIMEOUT_TIM)
	{
		this->online_flag = 0;
	}
	else if (set_orgin_flag > 0)
	{
		set_orgin_flag --;
		this->cmd_set_orgin();
	}
	else
	{
		this->online_flag = 1;
		if (H7_ctrBoard.deforceFlag == 0)
		{
			switch (this->ctr_mod)
			{
			case pos:
				if (angleController == NULL)
				{
					this->cmd_pos(this->position_t);
					break;
				}
				else
				{
					this->speed_t = this->angleController->Calc(this->position_t);
				}
			case spd:
				if (speedController == NULL)
				{
					this->cmd_rpm(this->speed_t);
					break;
				}
				else
				{
					this->current_t = this->speedController->Calc(this->speed_t);
				}
			case cur:
				this->cmd_cur(this->current_t);
			}
		}
		else
		{
			this->cmd_cur(0);
		}
	}
}