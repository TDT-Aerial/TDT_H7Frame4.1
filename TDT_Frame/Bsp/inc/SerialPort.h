#ifndef _SERIALPORT_H
#define _SERIALPORT_H

#include "board.h"
#include "RTOS_Task.h"



class SerialPort : public RTOS_Task
{
public:
    uint8_t serialPort_uartId;
	
    typedef struct
    {
        uint32_t baud_rate;
        UART_HandleTypeDef *huartx;
        uint8_t *rx_buff;
        uint8_t *tx_buff;
        uint16_t rx_len;
        uint16_t tx_len;
        struct
        {
            uint8_t advanced_if : 1;
            uint32_t StopBits;
            uint32_t Parity;

        } advanced_setting;

    } SerialPort_Config;
    SerialPort_Config Port_config;

public:
    SerialPort(SerialPort_Config Port_config_, os_pthread SerialPort_callback, uint16_t size = SERIAL_PORT_TASK_SIZE) : Port_config(Port_config_), RTOS_Task(SerialPort_callback, osPriorityRealtime, size)
    {
        serialPort_uartId = huart_ptr_to_id(Port_config.huartx);
    };

    void SerialPort_Begin();
    void SerialPort_Wait();
    
	void SerialPort_Send_Len(uint16_t len){USART_Port_Send(this->serialPort_uartId, Port_config.tx_buff, len);};
	void SerialPort_Send_Buf(uint8_t* buf, uint16_t len){USART_Port_Send(this->serialPort_uartId, buf, len);};
	uint64_t SerialPort_recvTime(){return usart_features_list[serialPort_uartId].time_stamp;}
    virtual void SerialPort_Handler(uint8_t *buf, uint16_t len){}
	virtual void SerialPort_Send();
};

#endif