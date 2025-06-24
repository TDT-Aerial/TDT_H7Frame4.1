#include "frame_can.h"
#include "can_calculate.h"
#include "motor.h"
#include "task.h"
#include "CAN_Msg.h"

Can Can1;
Can Can2;
//Can Can3;

//FDCAN_RxHeaderTypeDef fdcan_RxHeader1;
//FDCAN_RxHeaderTypeDef fdcan_RxHeader2;
//FDCAN_RxHeaderTypeDef fdcan_RxHeader3;
canRxMsg canRxMsg1;
canRxMsg canRxMsg2;
canRxMsg canRxMsg3;


/// @brief can send msg
/// @param data data array to be send
/// @param hfdcan handle of the can
/// @param id can id
void canTx(uint8_t data[8], FDCAN_HandleTypeDef *hfdcan, uint32_t id)
{

	fdcanx_send_data(hfdcan, id, data, 8);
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

	fdcanx_send_data(hfdcan, id, Data, 8);
	
	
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
				CAN_RxMsg::CAN_Msg_Handler(canRxMsg1.fdcan_RxHeader.Identifier, CAN1, canRxMsg1.data);
				Can1.Motor_Information_Calculate(Can_1, &canRxMsg1);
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
				CAN_RxMsg::CAN_Msg_Handler(canRxMsg2.fdcan_RxHeader.Identifier, CAN2, canRxMsg2.data);
				Can2.Motor_Information_Calculate(Can_2, &canRxMsg2);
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
				CAN_RxMsg::CAN_Msg_Handler(canRxMsg3.fdcan_RxHeader.Identifier, CAN3, canRxMsg3.data);
			}
			
		}
	}
}