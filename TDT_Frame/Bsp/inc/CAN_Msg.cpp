/**
 * @brief : can message class based on hash table
 * @author : YPF
*/


#include "CAN_Msg.h"


HashTable<uint32_t, CAN_RxMsg*, CAN_MSG_NUM> CAN_RxMsg::can_msg_hash1;
HashTable<uint32_t, CAN_RxMsg*, CAN_MSG_NUM> CAN_RxMsg::can_msg_hash2;
HashTable<uint32_t, CAN_RxMsg*, CAN_MSG_NUM> CAN_RxMsg::can_msg_hash3;


CAN_RxMsg::CAN_RxMsg(CAN_Port canPort_, uint32_t can_id_)
{
	this->canPort = canPort_;
	this->can_id = can_id_;
	
	switch (canPort_)
	{
		case CAN1:
			can_msg_hash1.insert(can_id_, this);
			break;
		case CAN2:
			can_msg_hash2.insert(can_id_, this);
			break;
		case CAN3:
			can_msg_hash3.insert(can_id_, this);
			break;
		
	}
	
}




void CAN_RxMsg::CAN_Msg_Handler(uint32_t std_id, CAN_Port port_, uint8_t* data)
{
	
	CAN_RxMsg* TMP_PTR;
	
	switch (port_)
	{
		case CAN1:
			TMP_PTR = CAN_RxMsg::can_msg_hash1.find(std_id);
			break;
		case CAN2:
			TMP_PTR = CAN_RxMsg::can_msg_hash2.find(std_id);
			break;
		case CAN3:
			TMP_PTR = CAN_RxMsg::can_msg_hash3.find(std_id);
			break;
		
	}
	if (TMP_PTR != NULL)
	{
		TMP_PTR->recvFreq = 1/(sysTimer_getHalTimeS() - TMP_PTR->recvTime_f);
		TMP_PTR->recvTime_f = sysTimer_getHalTimeS();
		TMP_PTR->recvTime = sysTimer_getTimeUs();
		TMP_PTR->calc(data);
	}

}

