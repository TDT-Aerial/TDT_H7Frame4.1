#ifndef _FRAME_CAN_H
#define _FRAME_CAN_H


#include "board.h"


typedef struct
{
	FDCAN_RxHeaderTypeDef fdcan_RxHeader;
	uint8_t data[8];
}canRxMsg;


///@addtogroup TDT_BSP_CAN
///@{

//void canInit();
//void TDT_Can_Tx(vec4f* value,CAN_TypeDef * can_x,uint32_t id);
void canTx(float *data,FDCAN_HandleTypeDef *hfdcan, uint32_t id);
void canTx(uint8_t data[8], FDCAN_HandleTypeDef *hfdcan, uint32_t id);
void fdcan1_rx_callback(void);
void fdcan2_rx_callback(void);
void fdcan3_rx_callback(void);


#endif
