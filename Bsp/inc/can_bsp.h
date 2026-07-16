#ifndef __CAN_BSP_H__
#define __CAN_BSP_H__
#include "main.h"
#include "fdcan.h"



extern float can1_send_tim ;
extern float can1_send_freq;
extern uint64_t can1_send_num ;
extern float can2_send_tim ;
extern float can2_send_freq;
extern uint64_t can2_send_num ;
void can_bsp_init(void);
void can_filter_init(void);
uint8_t fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len);
uint8_t fdcanx_send_ext_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint32_t ext_id, uint8_t *data, uint32_t len);
uint8_t fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint8_t *buf);
void FDCAN_BusOff_Recovery(FDCAN_HandleTypeDef *hfdcan);
//void fdcan1_rx_callback(void);
//void fdcan2_rx_callback(void);
//void fdcan3_rx_callback(void);

#endif /* __CAN_BSP_H_ */

