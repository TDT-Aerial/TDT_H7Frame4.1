#include "SerialPort.h"

void SerialPort::SerialPort_Begin()
{
	if (this->serialPort_uartId == USBID_IN_FEATURE_LIST)
	{
		USB_Port_Init(Port_config.rx_buff, Port_config.rx_len);
		return;
	}
    if (Port_config.advanced_setting.advanced_if)
    {
        HAL_UART_DeInit(Port_config.huartx);
        Port_config.huartx->Init.StopBits = Port_config.advanced_setting.StopBits;
        Port_config.huartx->Init.Parity = Port_config.advanced_setting.Parity;
        HAL_UART_Init(Port_config.huartx);
    }
    usart_port_init(Port_config.baud_rate, Port_config.huartx,
                    Port_config.rx_buff, Port_config.rx_len);
}

void SerialPort::SerialPort_Wait()
{
    USART_Port_Wait(serialPort_uartId);
	this->SerialPort_Handler(this->Port_config.rx_buff, usart_features_list[serialPort_uartId].usartMail.recv_len);
}

void SerialPort::SerialPort_Send()
{
   USART_Port_Send(this->serialPort_uartId, Port_config.tx_buff, Port_config.tx_len);
    //HAL_UART_Transmit_DMA(Port_config.huartx, Port_config.tx_buff, Port_config.tx_len);
}