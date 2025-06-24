#ifndef _CAN_MSG_H
#define _CAN_MSG_H

#include "board.h"
#include "HashTable.h"

#define CAN_MSG_NUM 30
typedef enum
{
	CAN1 = 0,
	CAN2 = 1,
	CAN3 = 2
}CAN_Port;
class CAN_RxMsg
{
public:
	CAN_Port canPort;
//	FDCAN_HandleTypeDef *hfdcan;
	uint32_t can_id;
	uint64_t recvTime;
	float recvTime_f;
	float recvFreq;
//	uint8_t data[8];
public:
	static HashTable<uint32_t, CAN_RxMsg*, CAN_MSG_NUM> can_msg_hash1;
	static HashTable<uint32_t, CAN_RxMsg*, CAN_MSG_NUM> can_msg_hash2;
	static HashTable<uint32_t, CAN_RxMsg*, CAN_MSG_NUM> can_msg_hash3;


	CAN_RxMsg(CAN_Port canPort_, uint32_t can_id_);
	CAN_RxMsg(){};
	static void CAN_Msg_Handler(uint32_t std_id, CAN_Port port_, uint8_t* data);
	virtual void calc(uint8_t* data){};
	
	
};




#endif
