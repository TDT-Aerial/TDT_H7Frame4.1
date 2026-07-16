#include "NOOPLOOP.h"

void nl_uwb::data_prase(uint8_t* buff_, uint8_t rx_len)
{
	if (buff_[0] == 0x55 && buff_[buff_[2] - 1] == check_sum(buff_, buff_[2]))
	{
		
		if (buff_[1] == anchor_data_id)
		{
			uint8_t num = (buff_[2] - 25)/16;
			node_num = num;
			
			memcpy(node_raw_dat[0].data,buff_+24,num*16);
			for (uint8_t i = 0; i < num; i++)
			{
				
				
				uint8_t match_if = 0;
				for (uint8_t j = 0; j < node_list_num; j++)
				{
					if (node_raw_dat[i].id == node_dat[j].id)
					{
						match_if = 1;
						node_dat[j].alpha = (float)node_raw_dat[i].ang0_100/100;
						node_dat[j].beta = (float)node_raw_dat[i].ang1_100/100;
						node_dat[j].dis = (float)node_raw_dat[i].dis_1000/1000;
					}
					
				}
				if (match_if == 0)
				{
					node_dat[node_list_num].id = node_raw_dat[i].id;
					if (node_list_num < 3)
						node_list_num++;
				}
			}
			
		}
	}
}