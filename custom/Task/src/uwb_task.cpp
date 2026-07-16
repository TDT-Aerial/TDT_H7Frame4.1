#include "uwb_task.h"



//uwb_port local_uwb;
//float x,y;
//void UwbParseTask(const void* argument)
//{
//	local_uwb.SerialPort_Begin();
//	while(1)
//	{
//		local_uwb.SerialPort_Wait();
//		local_uwb.data_prase(local_uwb.rx_data, 10);
//		x=local_uwb.node_dat[0].dis*cosf(local_uwb.node_dat[0].alpha*3.14/180);
//		y=local_uwb.node_dat[0].dis*sinf(local_uwb.node_dat[0].alpha*3.14/180);
//		USB_printf("%f,%f\n", x,y);
//		//osDelay(1);
//	}
//}