#ifndef __UART_BSP_H__
#define __UART_BSP_H__

#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"

/**
 * @brief :各串口在串口特性值列表中的排序
*/
#define U1ID_IN_FEATURE_LIST 	0
#define U2ID_IN_FEATURE_LIST 	1
#define U3ID_IN_FEATURE_LIST 	2
#define U5ID_IN_FEATURE_LIST 	3
#define U7ID_IN_FEATURE_LIST 	4
#define U10ID_IN_FEATURE_LIST 	5
#define USBID_IN_FEATURE_LIST 	6
#define SERIAL_PORT_NUM				7
/**
 * @brief :串口信号掩码
*/
#define UART_AVAILABLE 0x01

#define USART_SEND_OUT_TIME 0

typedef enum
{
    OLD,        //this means the msg you read id already old now
    DMA_IT,     //this means the msg updating comes from DMA IT
    IDEL_IT,    //this means the msg updating comes from IDEL IT
    ERR         //this means the msg updating ERR
}usart_IT_type; //to inform us the type of the msg update

typedef struct 
{
    /* data */
    uint8_t *data;      //the pointer of the buffer to recv the msg
    uint16_t len;        //the max length of the msg
    uint8_t recv_len;   //the length of the msg
}usart_mail;            //about the msg received

typedef struct 
{
    /* data */
    UART_HandleTypeDef* huartx;
    usart_mail usartMail;
    usart_IT_type IT_Type;
	uint64_t time_stamp;
    uint8_t busy;

    /*RTOS*/
	osSemaphoreDef_t uart_semaphore_def;
	osSemaphoreId uart_semaphore;
	
	osSemaphoreDef_t uart_tx_semaphore_def;
	osSemaphoreId uart_tx_semaphore;
    
    

}usart_features;
extern usart_features usart_features_list[SERIAL_PORT_NUM];

uint8_t huart_ptr_to_id(UART_HandleTypeDef *huartx_);

uint8_t huart_ptr_to_id(UART_HandleTypeDef *huartx_);

void usart_port_init(uint32_t baud_rate, UART_HandleTypeDef *huartx_, uint8_t *buf_ptr, uint16_t buf_len);

void USART_Port_Wait(uint8_t usart_id);

void USART_Port_Send(uint8_t usart_id, uint8_t *buf, uint16_t len);

void USB_Port_Wait();

void USB_Port_Send(uint8_t* buf, uint16_t len);

void USB_printf(char* format, ...);

void USB_Port_Init(uint8_t *buf_ptr, uint16_t buf_len);

#endif /*__UART_BSP_H__ */
