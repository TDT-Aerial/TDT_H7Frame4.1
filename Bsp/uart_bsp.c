/**
 * @brief :Serial bottom program
 * @author :YPF
 * @date :2025.9.17
 * @note :This is the C language base of serial port configuration
 * 		and processing, these codes are related to the type of development
 * 		board, you can change the configuration by modifying this file
 * @note :edition:
 * 			20.09.17--the first edition
 */
#include "uart_bsp.h"
#include "string.h"
#include "usart.h"
#include "stm32h7xx_hal_uart.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "sysTimer.h"
#include "usbd_cdc_if.h"
#include "usbd_core.h"
#include "usbd_cdc.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>


uint8_t USB_Buff[64];
uint8_t printf_buffer[63];
usart_features usart_features_list[SERIAL_PORT_NUM]; // List of uart port feature values

/// @brief translate the huartx to the id of itself in the feature list
/// @param huartx_ the huart
/// @return none
uint8_t huart_ptr_to_id(UART_HandleTypeDef *huartx_)
{
	uint8_t usart_id;
	if (huartx_ == &huart1)
	{
		usart_id = U1ID_IN_FEATURE_LIST;
	}
	if (huartx_ == &huart2)
	{
		usart_id = U2ID_IN_FEATURE_LIST;
	}
	if (huartx_ == &huart3)
	{
		usart_id = U3ID_IN_FEATURE_LIST;
	}
	if (huartx_ == &huart5)
	{
		usart_id = U5ID_IN_FEATURE_LIST;
	}
	if (huartx_ == &huart7)
	{
		usart_id = U7ID_IN_FEATURE_LIST;
	}
	if (huartx_ == &huart10)
	{
		usart_id = U10ID_IN_FEATURE_LIST;
	}
	return usart_id;
}

/// @brief init the uart port
/// @param baud_rate baud rate of the port
/// @param huartx_ Serial port handle
/// @param buf_ptr the pointer of the uart buffer
/// @param buf_len the max length of the buff
void usart_port_init(uint32_t baud_rate, UART_HandleTypeDef *huartx_, uint8_t *buf_ptr, uint16_t buf_len)
{
	
	
	HAL_UART_DeInit(huartx_);
	huartx_->Init.BaudRate = baud_rate;
	HAL_UART_Init(huartx_);
	
	
	uint8_t usart_id = huart_ptr_to_id(huartx_);
	usart_features_list[usart_id].usartMail.data = buf_ptr;
	usart_features_list[usart_id].usartMail.len = buf_len;
	usart_features_list[usart_id].huartx = huartx_;
	usart_features_list[usart_id].uart_semaphore = osSemaphoreCreate(&usart_features_list[usart_id].uart_semaphore_def,1);
	
	HAL_UARTEx_ReceiveToIdle_DMA(huartx_, usart_features_list[usart_id].usartMail.data, usart_features_list[usart_id].usartMail.len * 2); //start to recv data
}


void USB_Port_Init(uint8_t *buf_ptr, uint16_t buf_len)
{
	
	usart_features_list[USBID_IN_FEATURE_LIST].usartMail.data = buf_ptr;
	usart_features_list[USBID_IN_FEATURE_LIST].usartMail.len = buf_len;

	//usart_features_list[usart_id].uart_mutex = osMutexCreate(&usart_features_list[usart_id].uart_mutex_def);
	//usart_features_list[usart_id].uart_mutex = osRecursiveMutexCreate(&usart_features_list[usart_id].uart_mutex_def);
	usart_features_list[USBID_IN_FEATURE_LIST].uart_semaphore = osSemaphoreCreate(&usart_features_list[USBID_IN_FEATURE_LIST].uart_semaphore_def,1);
	usart_features_list[USBID_IN_FEATURE_LIST].uart_tx_semaphore = osSemaphoreCreate(&usart_features_list[USBID_IN_FEATURE_LIST].uart_tx_semaphore_def,1);
}

void USB_Port_Wait()
{
	USART_Port_Wait(USBID_IN_FEATURE_LIST);
}

void USB_Port_Send(uint8_t* buf, uint16_t len)
{
	CDC_Transmit_HS(buf, len);
	
}

void USB_printf(char* format, ...)
{
	va_list args;
    va_start(args, format); // 初始化va_list
    //vprintf(format, args);  // 使用vprintf输出
	uint8_t len = 62;
	//char string_buf[1];
	//len =  vsnprintf(string_buf, sizeof(string_buf), format, args) > 63 ? 63 : vsnprintf(string_buf, sizeof(string_buf), format, args);
	
	vsnprintf((char *)printf_buffer, len+1, format, args);
	
	
	CDC_Transmit_HS(printf_buffer, strlen((char*)printf_buffer));
	
    va_end(args);           // 清理va_list
}
/// @brief wait until the uart port get any data
/// @param usart_id id of the uart port in the feature list
void USART_Port_Wait(uint8_t usart_id)
{
	
	osStatus sta = osSemaphoreWait(usart_features_list[usart_id].uart_semaphore,osWaitForever);
	if (usart_id == USBID_IN_FEATURE_LIST)
	{
		return;
	}
	if (sta != osOK)
	{
		usart_features_list[usart_id].IT_Type = ERR;
		return;
	}
	usart_features_list[usart_id].IT_Type = OLD;
}
/// @brief Serial port receives event centralized handler function
/// @param huart the handle of the uart
/// @param Size the size of the pack received
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	uint8_t usart_id = huart_ptr_to_id(huart);
	usart_features_list[usart_id].time_stamp = sysTimer_getTimeUs();
	if (Size <= usart_features_list[usart_id].usartMail.len)
	{
		//if (usart_features_list[usart_id].IT_Type == OLD)
		{
			//osRecursiveMutexRelease(usart_features_list[usart_id].uart_mutex);
			osSemaphoreRelease(usart_features_list[usart_id].uart_semaphore);
			
		}
		usart_features_list[usart_id].IT_Type = IDEL_IT;
		usart_features_list[usart_id].usartMail.recv_len = Size;

		
		
		HAL_UARTEx_ReceiveToIdle_DMA(huart, usart_features_list[usart_id].usartMail.data, usart_features_list[usart_id].usartMail.len * 2); // 接收完毕后重启
	}
	else // handle the err that the length of the received data is greater than usart_features_list[usart_id].usartMail.len
	{
		usart_features_list[usart_id].IT_Type = ERR;
		usart_features_list[usart_id].usartMail.recv_len = 0;
		HAL_UARTEx_ReceiveToIdle_DMA(huart, usart_features_list[usart_id].usartMail.data, usart_features_list[usart_id].usartMail.len * 2); // 接收完毕后重启
		memset(usart_features_list[usart_id].usartMail.data, 0, usart_features_list[usart_id].usartMail.len);
	}
}




/// @brief handle the uart err
/// @param huart the handle of the uart
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	uint8_t usart_id = huart_ptr_to_id(huart);
	usart_features_list[usart_id].IT_Type = ERR;
	usart_features_list[usart_id].usartMail.recv_len = 0;
	HAL_UARTEx_ReceiveToIdle_DMA(usart_features_list[usart_id].huartx,
								 usart_features_list[usart_id].usartMail.data,
								 usart_features_list[usart_id].usartMail.len * 2); // restart to receive
	memset(usart_features_list[usart_id].usartMail.data, 0,
		   usart_features_list[usart_id].usartMail.len);
}


/// @brief send a u8 array through the selected usart port
/// @param usart_id the id of the usart port
/// @param buf the array to be send
/// @param len the length of the array
void USART_Port_Send(uint8_t usart_id, uint8_t *buf, uint16_t len)
{
	if (usart_id == USBID_IN_FEATURE_LIST)
	{
		USB_Port_Send(buf, len);
		return;
	}
//	osStatus sta = osSemaphoreWait(usart_features_list[usart_id].uart_tx_semaphore,osWaitForever);
//	if (sta != osOK)
//	{
//		//usart_features_list[usart_id].IT_Type = ERR;
//		//return;
//	}
//	uint8_t i = 0;
//	while (i < USART_SEND_OUT_TIME && usart_features_list[usart_id].busy)
//	{
//		/*wait while the last msg is transmiting*/
//		osDelay(1);
//		i++;
//	}
	usart_features_list[usart_id].busy = 1;
	HAL_UART_Transmit_DMA(usart_features_list[usart_id].huartx, buf, len);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	uint8_t usart_id = huart_ptr_to_id(huart);
	usart_features_list[usart_id].busy = 0;
	//osSemaphoreRelease(usart_features_list[usart_id].uart_tx_semaphore);
}