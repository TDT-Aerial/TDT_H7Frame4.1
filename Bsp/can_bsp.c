#include "can_bsp.h"
#include "sysTimer.h"


float can1_send_tim = 0;
float can1_send_freq;
uint64_t can1_send_num = 0;
float can2_send_tim = 0;
float can2_send_freq;
uint64_t can2_send_num = 0;

void FDCAN_BusOff_Recovery(FDCAN_HandleTypeDef *hfdcan)
{
    // 1. Í£Ö¹ FDCAN
    //HAL_FDCAN_DeleteFilter(hfdcan, 0);
    HAL_FDCAN_Stop(hfdcan);

    // 2. Èí¼þ¸´Î» FDCAN ºËÐÄ
    hfdcan->Instance->CCCR |= FDCAN_CCCR_CCE;  // ÅäÖÃÊ¹ÄÜ
    hfdcan->Instance->CCCR |= FDCAN_CCCR_INIT; // ½øÈë³õÊ¼»¯

    // 3. Çå³ý BUSOFF ±êÖ¾ & ¸´Î»´íÎó¼ÆÊýÆ÷
    __HAL_FDCAN_CLEAR_FLAG(hfdcan, FDCAN_FLAG_BUS_OFF);
    hfdcan->Instance->ECR = 0x00000000; // ÇåÁã TEC/REC

    // 4. ÍË³ö³õÊ¼»¯
    hfdcan->Instance->CCCR &= ~FDCAN_CCCR_INIT;
    hfdcan->Instance->CCCR &= ~FDCAN_CCCR_CCE;

    // 5. ÖØÐÂÆô¶¯
    HAL_FDCAN_Start(hfdcan);
}


/**
************************************************************************
* @brief:      	can_bsp_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN Ê¹ÄÜ
************************************************************************
**/
void can_bsp_init(void)
{
	can_filter_init();
	HAL_FDCAN_Start(&hfdcan1);                               //¿ªÆôFDCAN
	HAL_FDCAN_Start(&hfdcan2);
	HAL_FDCAN_Start(&hfdcan3);
	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	// ÄãµÄ FDCAN ³õÊ¼»¯Íê³Éºó£¬¼ÓÕâÒ»¾ä£º
	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_TX_FIFO_EMPTY, FDCAN_TX_BUFFER0);
	HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_TX_FIFO_EMPTY, FDCAN_TX_BUFFER0);
	HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_TX_FIFO_EMPTY, FDCAN_TX_BUFFER0);
}
/**
************************************************************************
* @brief:      	can_filter_init(void)
* @param:       void
* @retval:     	void
* @details:    	CANÂË²¨Æ÷³õÊ¼»¯
************************************************************************
**/
void can_filter_init(void)
{
	//taskENTER_CRITICAL();
	FDCAN_FilterTypeDef fdcan_filter;
	
	fdcan_filter.IdType = FDCAN_STANDARD_ID;                       //±ê×¼ID
	fdcan_filter.FilterIndex = 0;                                  //ÂË²¨Æ÷Ë÷Òý                   
	fdcan_filter.FilterType = FDCAN_FILTER_RANGE;                  //ÂË²¨Æ÷ÀàÐÍ
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;           //¹ýÂËÆ÷0¹ØÁªµ½FIFO0  
	fdcan_filter.FilterID1 = 0x0000;                               //32Î»ID
	fdcan_filter.FilterID2 = 0x0000;                               //Èç¹ûFDCANÅäÖÃÎª´«Í³Ä£Ê½µÄ»°£¬ÕâÀïÊÇ32Î»ÑÚÂë
	if(HAL_FDCAN_ConfigFilter(&hfdcan1,&fdcan_filter)!=HAL_OK) 		 //ÂË²¨Æ÷³õÊ¼»¯
	{
		Error_Handler();
	}
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan1, FDCAN_CFG_RX_FIFO0, 1);
	if(HAL_FDCAN_ConfigFilter(&hfdcan2,&fdcan_filter)!=HAL_OK) 		 //ÂË²¨Æ÷³õÊ¼»¯
	{
		Error_Handler();
	}
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan2, FDCAN_CFG_RX_FIFO0, 1);
	if(HAL_FDCAN_ConfigFilter(&hfdcan3,&fdcan_filter)!=HAL_OK) 		 //ÂË²¨Æ÷³õÊ¼»¯
	{
		Error_Handler();
	}
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan3, FDCAN_CFG_RX_FIFO0, 1);
//	FDCAN_FilterTypeDef fdcan_filter;
//	
//	fdcan_filter.IdType = FDCAN_STANDARD_ID;                       //±ê×¼ID
//	fdcan_filter.FilterIndex = 0;                                  //ÂË²¨Æ÷Ë÷Òý                   
//	fdcan_filter.FilterType = FDCAN_FILTER_DUAL;                   //ÔÊÐí½ÓÊÕÁ½¸öID
//	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;           //¹ýÂËÆ÷0¹ØÁªµ½FIFO0  
//	fdcan_filter.FilterID1 = 0x111;                               //32Î»ID
//	fdcan_filter.FilterID2 = 0x222;                               //½ÓÊÕID1
//	HAL_FDCAN_ConfigFilter(&hfdcan1,&fdcan_filter); 		 				  //½ÓÊÕID2
//	HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
//	HAL_FDCAN_ConfigFifoWatermark(&hfdcan1, FDCAN_CFG_RX_FIFO0, 1);
	//taskEXIT_CRITICAL();
}




uint8_t fdcanx_send_ext_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint32_t ext_id, uint8_t *data, uint32_t len)
{
	if(__HAL_FDCAN_GET_FLAG(hfdcan, FDCAN_FLAG_BUS_OFF))
	{
		FDCAN_BusOff_Recovery(hfdcan);
	}		
	FDCAN_TxHeaderTypeDef TxHeader;
	
	
  TxHeader.Identifier = ((uint32_t)(id & 0x7FF) << 18)|(ext_id & 0x3FFFF);
  TxHeader.IdType = FDCAN_EXTENDED_ID;																// Òª×¼ID 
  TxHeader.TxFrameType = FDCAN_DATA_FRAME;														// Ë½ßÖ¡ 
  TxHeader.DataLength = len << 16;																		// ×¢ÌË½ßÓ¤×ˆ 
  TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;										// Ê¨×ƒÕ­Ï³×´Ì¬Ö¸Ê¾ 								
  TxHeader.BitRateSwitch = FDCAN_BRS_OFF;															// Ò»ßªÇ´à ‰Ò¤Ò¨Í˜ÃŠ 
  TxHeader.FDFormat = FDCAN_CLASSIC_CAN;															// Ç•Í¨CANÙ±Ê½ 
  TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;										// ÔƒÔš×¢ÌË‚Ý¾FIFOà ˜×†, Ò»Õ¦Ô¢ 
  TxHeader.MessageMarker = 0x00; 			// ÔƒÔšØ´×†Õ½TX EVENT FIFOÖ„Ð»Ï¢Maker4Ê¶Ò°Ð»Ï¢×´Ì¬Ã¬×¶Î§0Õ½0xFF                
    
	
	if (hfdcan == &hfdcan1)
	{
		can1_send_freq = 1/(sysTimer_getHalTimeS() - can1_send_tim);
		can1_send_tim = sysTimer_getHalTimeS();
	}
	else
	{
		can2_send_freq = 1/(sysTimer_getHalTimeS() - can2_send_tim);
		can2_send_tim = sysTimer_getHalTimeS();
	}
	
	if (hfdcan == &hfdcan1)
	{
		can1_send_num++;
	}
	else
	{
	  can2_send_num++;
	}
	
  if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK) 
  {
	  
	  
	  delay_us(70);
		return 1;//×¢Ì
  }
  delay_us(70);
	return 0;	
}

/**
************************************************************************
* @brief:      	fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
* @param:       hfdcan£ºFDCAN¾ä±ú
* @param:       id£ºCANÉè±¸ID
* @param:       data£º·¢ËÍµÄÊý¾Ý
* @param:       len£º·¢ËÍµÄÊý¾Ý³¤¶È
* @retval:     	void
* @details:    	·¢ËÍÊý¾Ý
************************************************************************
**/

uint8_t fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
{
	if(__HAL_FDCAN_GET_FLAG(hfdcan, FDCAN_FLAG_BUS_OFF))
	{
		FDCAN_BusOff_Recovery(hfdcan);
	}	
	FDCAN_TxHeaderTypeDef TxHeader;
	
  TxHeader.Identifier = id;
  TxHeader.IdType = FDCAN_STANDARD_ID;																// ±ê×¼ID 
  TxHeader.TxFrameType = FDCAN_DATA_FRAME;														// Êý¾ÝÖ¡ 
  TxHeader.DataLength = len << 16;																		// ·¢ËÍÊý¾Ý³¤¶È 
  TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;										// ÉèÖÃ´íÎó×´Ì¬Ö¸Ê¾ 								
  TxHeader.BitRateSwitch = FDCAN_BRS_OFF;															// ²»¿ªÆô¿É±ä²¨ÌØÂÊ 
  TxHeader.FDFormat = FDCAN_CLASSIC_CAN;															// ÆÕÍ¨CAN¸ñÊ½ 
  TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;										// ÓÃÓÚ·¢ËÍÊÂ¼þFIFO¿ØÖÆ, ²»´æ´¢ 
  TxHeader.MessageMarker = 0x00; 			// ÓÃÓÚ¸´ÖÆµ½TX EVENT FIFOµÄÏûÏ¢MakerÀ´Ê¶±ðÏûÏ¢×´Ì¬£¬·¶Î§0µ½0xFF                
    
	
	if (hfdcan == &hfdcan1)
	{
		can1_send_freq = 1/(sysTimer_getHalTimeS() - can1_send_tim);
		can1_send_tim = sysTimer_getHalTimeS();
	}
	else
	{
		can2_send_freq = 1/(sysTimer_getHalTimeS() - can2_send_tim);
		can2_send_tim = sysTimer_getHalTimeS();
	}
	
	if (hfdcan == &hfdcan1)
	{
		can1_send_num++;
	}
	else
	{
	  can2_send_num++;
	}
	
  if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK) 
  {
	  
	  
	  delay_us(110);
		return 1;//·¢ËÍ
  }
  delay_us(110);
	return 0;	
}



///**
//************************************************************************
//* @brief:      	fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint8_t *buf)
//* @param:       hfdcan£ºFDCAN¾ä±ú
//* @param:       buf£º½ÓÊÕÊý¾Ý»º´æ
//* @retval:     	½ÓÊÕµÄÊý¾Ý³¤¶È
//* @details:    	½ÓÊÕÊý¾Ý
//************************************************************************
//**/
//uint8_t fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint8_t *buf)
//{	
//	FDCAN_RxHeaderTypeDef fdcan_RxHeader;
//  if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &fdcan_RxHeader, buf)!=HAL_OK)
//		return 0;//½ÓÊÕÊý¾Ý
//  return fdcan_RxHeader.DataLength>>16;	
//}
///**
//************************************************************************
//* @brief:      	HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
//* @param:       hfdcan£»FDCAN¾ä±ú
//* @param:       RxFifo0ITs£ºÖÐ¶Ï±êÖ¾Î»
//* @retval:     	void
//* @details:    	HAL¿âµÄFDCANÖÐ¶Ï»Øµ÷º¯Êý
//************************************************************************
//**/
//void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
//{
//  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
//  {
//		if(hfdcan == &hfdcan1)
//		{
//			fdcan1_rx_callback();
//		}
//		if(hfdcan == &hfdcan2)
//		{
//			fdcan2_rx_callback();
//		}
//		if(hfdcan == &hfdcan3)
//		{
//			fdcan3_rx_callback();
//		}
//	}
//}
///**
//************************************************************************
//* @brief:      	fdcan_rx_callback(void)
//* @param:       void
//* @retval:     	void
//* @details:    	¹©ÓÃ»§µ÷ÓÃµÄ½ÓÊÕÈõº¯Êý
//************************************************************************
//**/
//uint8_t rx_data1[8] = {0};
//void fdcan1_rx_callback(void)
//{
//	fdcanx_receive(&hfdcan1, rx_data1);
//}
//uint8_t rx_data2[8] = {0};
//void fdcan2_rx_callback(void)
//{
//	fdcanx_receive(&hfdcan2, rx_data2);
//}
//uint8_t rx_data3[8] = {0};
//void fdcan3_rx_callback(void)
//{
//	fdcanx_receive(&hfdcan3, rx_data3);
//}
