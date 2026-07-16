#ifndef _FRAME_CAN_H
#define _FRAME_CAN_H


#include "board.h"

typedef enum
{
	rest,
	start,
	work
}can_tx_status;

typedef struct
{
	FDCAN_RxHeaderTypeDef fdcan_RxHeader;
	uint8_t data[8];
}canRxMsg;

typedef struct
{
	FDCAN_TxHeaderTypeDef fdcan_TxHeader;
	uint8_t data[8];
}canTxMsg;

///@addtogroup TDT_BSP_CAN
///@{
void can_tx_init();
//void canInit();
//void TDT_Can_Tx(vec4f* value,CAN_TypeDef * can_x,uint32_t id);
void canTx(float *data,FDCAN_HandleTypeDef *hfdcan, uint32_t id);
void canTx(uint8_t data[8], FDCAN_HandleTypeDef *hfdcan, uint32_t id);
void fdcan1_rx_callback(void);
void fdcan2_rx_callback(void);
void fdcan3_rx_callback(void);
void can_ext_send(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint32_t ext_id, uint8_t *data, uint32_t len);
void can_send(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len);
void canCheck();
#endif
