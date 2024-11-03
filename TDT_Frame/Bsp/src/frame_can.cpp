#include "frame_can.h"
#include "can_calculate.h"
#include "motor.h"
#include "task.h"


Can Can1;
Can Can2;
//Can Can3;

//FDCAN_RxHeaderTypeDef fdcan_RxHeader1;
//FDCAN_RxHeaderTypeDef fdcan_RxHeader2;
//FDCAN_RxHeaderTypeDef fdcan_RxHeader3;
canRxMsg canRxMsg1;
canRxMsg canRxMsg2;
canRxMsg canRxMsg3;

void canTx(uint8_t data[8], FDCAN_HandleTypeDef *hfdcan, uint32_t id)
{
	//taskENTER_CRITICAL();
	fdcanx_send_data(hfdcan, id, data, 8);
	//taskEXIT_CRITICAL();
}

void canTx(float *data,FDCAN_HandleTypeDef *hfdcan, uint32_t id)
{
	//taskENTER_CRITICAL();
	static uint8_t Data[8];
	Data[0] = (uint8_t)((int16_t)*data >> 8);
	Data[1] = (uint8_t)(*data);
	Data[2] = (uint8_t)((int16_t) * (data + 1) >> 8);
	Data[3] = (uint8_t)(*(data + 1));
	Data[4] = (uint8_t)((int16_t) * (data + 2) >> 8);
	Data[5] = (uint8_t)(*(data + 2));
	Data[6] = (uint8_t)((int16_t) * (data + 3) >> 8);
	Data[7] = (uint8_t)(*(data + 3));
//	for (uint8_t i = 0; i < 8; i++)
//	{
//		Data[i] = 0;
//	}
	fdcanx_send_data(hfdcan, id, Data, 8);
	//taskEXIT_CRITICAL();
	
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	
  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
  {
		if(hfdcan == &hfdcan1)
		{
			//fdcan1_rx_callback();
			if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &canRxMsg1.fdcan_RxHeader, canRxMsg1.data)!=HAL_OK)
			{
				H7_ctrBoard.board_state_err = BOARD_CAN_RX_ERROR;
			}
			else
			{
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
				Can2.Motor_Information_Calculate(Can_2, &canRxMsg2);
			}
			//fdcan2_rx_callback();
		}
		if(hfdcan == &hfdcan3)
		{
			if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &canRxMsg3.fdcan_RxHeader, canRxMsg3.data)!=HAL_OK)
			{
				H7_ctrBoard.board_state_err = BOARD_CAN_RX_ERROR;
			}
			else
			{
			}
			//fdcan3_rx_callback();
		}
	}
}