#ifndef _UWB_TASK_H
#define _UWB_TASK_H

#include "board.h"
#include "SerialPort.h"
#include "NOOPLOOP.h"
#define UWB_DATA_LEN 100

void UwbParseTask(const void* argument);
class uwb_port : public SerialPort ,public nl_uwb
{
private:
	
	
public:
	
	uint8_t rx_data[UWB_DATA_LEN];
	uint8_t tx_data[UWB_DATA_LEN];
	
	uwb_port() : SerialPort({921600,&huart7,rx_data,
    tx_data, UWB_DATA_LEN,UWB_DATA_LEN,{0,0,0}}, UwbParseTask, 256), nl_uwb(anchor){};
	
	
};


#endif
