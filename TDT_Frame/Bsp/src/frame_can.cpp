#include "frame_can.h"
#include "can_calculate.h"
#include "motor.h"
#include "task.h"
#include "CAN_Msg.h"
#include "AK_Motor.h"
#include "RTOS_Task.h"

Can Can1;
Can Can2;
//Can Can3;
can_tx_status can_status1;
can_tx_status can_status2;
can_tx_status can_status3;
//FDCAN_RxHeaderTypeDef fdcan_RxHeader1;
//FDCAN_RxHeaderTypeDef fdcan_RxHeader2;
//FDCAN_RxHeaderTypeDef fdcan_RxHeader3;
canRxMsg canRxMsg1;
canRxMsg canRxMsg2;
canRxMsg canRxMsg3;
FreeRTOSQueue<canTxMsg> canTxQueue1;
FreeRTOSQueue<canTxMsg> canTxQueue2;
FreeRTOSQueue<canTxMsg> canTxQueue3;
void canCheck()
{
	
	if(__HAL_FDCAN_GET_FLAG(&hfdcan1, FDCAN_FLAG_BUS_OFF))
	{
		FDCAN_BusOff_Recovery(&hfdcan1);
		can_status1 = rest;
	}		
	if(__HAL_FDCAN_GET_FLAG(&hfdcan2, FDCAN_FLAG_BUS_OFF))
	{
		FDCAN_BusOff_Recovery(&hfdcan2);
		can_status2 = rest;
	}		
	if(__HAL_FDCAN_GET_FLAG(&hfdcan3, FDCAN_FLAG_BUS_OFF))
	{
		FDCAN_BusOff_Recovery(&hfdcan3);
		can_status3 = rest;
	}		
}
void can_tx_init()
{
	canTxQueue1.create(30);
	canTxQueue2.create(30);
	canTxQueue3.create(30);
	
}

void can_ext_send(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint32_t ext_id, uint8_t *data, uint32_t len)
{
	FDCAN_TxHeaderTypeDef TxHeader;
	
	
	TxHeader.Identifier = ((uint32_t)(id & 0x7FF) << 18)|(ext_id & 0x3FFFF);
	TxHeader.IdType = FDCAN_EXTENDED_ID;																// 要准ID 
	TxHeader.TxFrameType = FDCAN_DATA_FRAME;														// 私邼帧 
	TxHeader.DataLength = len << 16;																		// 注虓私邼婴讏 
	TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;										// 狮變窄铣状态指示 								
	TxHeader.BitRateSwitch = FDCAN_BRS_OFF;															// 一擢谴酄壱ひㄍ樏?
	TxHeader.FDFormat = FDCAN_CLASSIC_CAN;															// 菚通CAN俦式 
	TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;										// 詢詺注虓藗菥FIFO酄樧? 一咋寓 
	TxHeader.MessageMarker = 0x00; 			// 詢詺卮讍战TX EVENT FIFO謩谢息Maker4识野谢息状态矛锥围0战0xFF           

	
	if (hfdcan == &hfdcan1)
	{
		if (can_status1 == rest)
		{
			if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK) 
			{
				can_status1 = start;
			}
		}
		else
		{
			canTxMsg msg;
			memcpy(msg.data, data, len);
			msg.fdcan_TxHeader = TxHeader;
			if (!canTxQueue1.send(msg, 0))
			{
				if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK) 
				{
					can_status1 = start;
				}
			}
		}
	}
	
	if (hfdcan == &hfdcan2)
	{
		if (can_status2 == rest)
		{
			if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK) 
			{
				can_status2 = start;
			}
		}
		else
		{
			canTxMsg msg;
			memcpy(msg.data, data, len);
			msg.fdcan_TxHeader = TxHeader;
			if (!canTxQueue2.send(msg, 0))
			{
				if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK) 
				{
					can_status2 = start;
				}
			}
		}
	}
	
	if (hfdcan == &hfdcan3)
	{
		if (can_status3 == rest)
		{
			if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK) 
			{
				can_status3 = start;
			}
		}
		else
		{
			canTxMsg msg;
			memcpy(msg.data, data, len);
			msg.fdcan_TxHeader = TxHeader;
			if (!canTxQueue3.send(msg, 0))
			{
				if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK) 
				{
					can_status3 = start;
				}
			}
		}
	}
}
void can_send(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
{
	FDCAN_TxHeaderTypeDef TxHeader;
	
	TxHeader.Identifier = id;
	TxHeader.IdType = FDCAN_STANDARD_ID;																// 标准ID 
	TxHeader.TxFrameType = FDCAN_DATA_FRAME;														// 数据帧 
	TxHeader.DataLength = len << 16;																		// 发送数据长度 
	TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;										// 设置错误状态指示 								
	TxHeader.BitRateSwitch = FDCAN_BRS_OFF;															// 不开启可变波特率 
	TxHeader.FDFormat = FDCAN_CLASSIC_CAN;															// 普通CAN格式 
	TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;										// 用于发送事件FIFO控制, 不存储 
	TxHeader.MessageMarker = 0x00; 			// 用于复制到TX EVENT FIFO的消息Maker来识别消息状态，范围0到0xFF 

	
	if (hfdcan == &hfdcan1)
	{
		if (can_status1 == rest)
		{
			if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK) 
			{
				can_status1 = start;
			}
		}
		else
		{
			canTxMsg msg;
			memcpy(msg.data, data, len);
			msg.fdcan_TxHeader = TxHeader;
			canTxQueue1.send(msg, 0);
		}
	}
	
	if (hfdcan == &hfdcan2)
	{
		if (can_status2 == rest)
		{
			if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK) 
			{
				can_status2 = start;
			}
		}
		else
		{
			canTxMsg msg;
			memcpy(msg.data, data, len);
			msg.fdcan_TxHeader = TxHeader;
			canTxQueue2.send(msg, 0);
		}
	}
	
	if (hfdcan == &hfdcan3)
	{
		if (can_status3 == rest)
		{
			if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK) 
			{
				can_status3 = start;
			}
		}
		else
		{
			canTxMsg msg;
			memcpy(msg.data, data, len);
			msg.fdcan_TxHeader = TxHeader;
			canTxQueue3.send(msg, 0);
		}
	}
}

void HAL_FDCAN_TxFifoEmptyCallback(FDCAN_HandleTypeDef *hfdcan)
{
    canTxMsg msg;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	if (hfdcan == &hfdcan1)
	{
		if (canTxQueue1.receiveFromISR(msg, xHigherPriorityTaskWoken))
		{
			HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &msg.fdcan_TxHeader, msg.data);
			can_status1 = work;
		}
		else
		{
			can_status1 = rest;
		}
		
	}
	if (hfdcan == &hfdcan2)
	{
		if (canTxQueue2.receiveFromISR(msg, xHigherPriorityTaskWoken))
		{
			HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &msg.fdcan_TxHeader, msg.data);
			can_status2 = work;
		}
		else
		{
			can_status2 = rest;
		}
	}
	if (hfdcan == &hfdcan3)
	{
		if (canTxQueue3.receiveFromISR(msg, xHigherPriorityTaskWoken))
		{
			HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &msg.fdcan_TxHeader, msg.data);
			can_status3 = work;
		}
		else
		{
			can_status3 = rest;
		}
	}
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
/// @brief can send msg
/// @param data data array to be send
/// @param hfdcan handle of the can
/// @param id can id
void canTx(uint8_t data[8], FDCAN_HandleTypeDef *hfdcan, uint32_t id)
{

	//fdcanx_send_data(hfdcan, id, data, 8);
	can_send(hfdcan, id, data, 8);
}	

void canTx(float *data,FDCAN_HandleTypeDef *hfdcan, uint32_t id)
{
	
	static uint8_t Data[8];
	Data[0] = (uint8_t)((int16_t)*data >> 8);
	Data[1] = (uint8_t)(*data);
	Data[2] = (uint8_t)((int16_t) * (data + 1) >> 8);
	Data[3] = (uint8_t)(*(data + 1));
	Data[4] = (uint8_t)((int16_t) * (data + 2) >> 8);
	Data[5] = (uint8_t)(*(data + 2));
	Data[6] = (uint8_t)((int16_t) * (data + 3) >> 8);
	Data[7] = (uint8_t)(*(data + 3));

	can_send(hfdcan, id, Data, 8);
	
	
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	
  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
  {
		if(hfdcan == &hfdcan1)
		{
			
			if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &canRxMsg1.fdcan_RxHeader, canRxMsg1.data)!=HAL_OK)
			{
				H7_ctrBoard.board_state_err = BOARD_CAN_RX_ERROR;
			}
			else
			{
				if (canRxMsg1.fdcan_RxHeader.IdType == FDCAN_STANDARD_ID)
				{
					CAN_RxMsg::CAN_Msg_Handler(canRxMsg1.fdcan_RxHeader.Identifier, CAN1, canRxMsg1.data);
					Can1.Motor_Information_Calculate(Can_1, &canRxMsg1);
				}
				else
				{
					AK_RxMsg::AK_Msg_Handler(canRxMsg1.fdcan_RxHeader.Identifier, CAN1, canRxMsg1.data);
				}
			}

		}
		if(hfdcan == &hfdcan2)
		{
			if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &canRxMsg2.fdcan_RxHeader, canRxMsg2.data)!=HAL_OK)
			{
				H7_ctrBoard.board_state_err = BOARD_CAN_RX_ERROR;
			}
			else
			{
				if (canRxMsg2.fdcan_RxHeader.IdType == FDCAN_STANDARD_ID)
				{
					CAN_RxMsg::CAN_Msg_Handler(canRxMsg2.fdcan_RxHeader.Identifier, CAN2, canRxMsg2.data);
					Can2.Motor_Information_Calculate(Can_2, &canRxMsg2);
				}
				else
				{
					AK_RxMsg::AK_Msg_Handler(canRxMsg2.fdcan_RxHeader.Identifier, CAN2, canRxMsg2.data);
				}
			}
			
		}
		if(hfdcan == &hfdcan3)
		{
			if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &canRxMsg3.fdcan_RxHeader, canRxMsg3.data)!=HAL_OK)
			{
				H7_ctrBoard.board_state_err = BOARD_CAN_RX_ERROR;
			}
			else
			{
				if (canRxMsg3.fdcan_RxHeader.IdType == FDCAN_STANDARD_ID)
				{
					CAN_RxMsg::CAN_Msg_Handler(canRxMsg3.fdcan_RxHeader.Identifier, CAN3, canRxMsg3.data);
				}
				else
				{
					AK_RxMsg::AK_Msg_Handler(canRxMsg3.fdcan_RxHeader.Identifier, CAN3, canRxMsg3.data);
				}
			}
			
		}
	}
}