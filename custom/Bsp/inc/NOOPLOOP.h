#ifndef _NOOPLOOP_H
#define _NOOPLOOP_H

#include "board.h"



class nl_uwb
{
public:
	
	typedef enum
	{
		data_frame = 0x55,
		cmd_frame = 0x54,
	}header_type;
	typedef enum
	{
		anchor_data_id = 0x0B,
		tag_data_id = 0x08,
		rx_id = 0x09,
		tx_id = 0xF1,
	}fun_type;
	typedef enum
	{
		tag,
		anchor
	}role;
#pragma pack(1)		
	typedef union
	{
		uint8_t data[16];
		struct
		{
			uint8_t role;
			uint32_t id;
			int32_t dis_1000 : 24;
			int16_t ang0_100;
			int16_t ang1_100;
			uint16_t reserve;
			uint8_t fp_rssi;
			uint8_t rx_rssi;
		};
	}anchor_data;
	typedef union
	{
		uint8_t data[10];
		struct
		{
			uint8_t role;
			uint32_t id;
			int32_t dis_1000 : 24;
			uint8_t fp_rssi;
			uint8_t rx_rssi;
		};
	}tag_data;
#pragma pack(0)	
	role node_role;
	uint8_t id[4];
	void set_id(uint8_t id_[4])
	{
		memcpy(id, id_, 4);
	}
	uint8_t check_sum(uint8_t* buf, uint8_t len)
	{
		
		uint32_t sum = 0;
		for (uint8_t i = 0; i < len - 1; i++)
		{
			sum += buf[i];
		}
		return sum&0xFF;
	}
	typedef struct
	{
		uint32_t id;
		float dis;
		float alpha;
		float beta;
	}uwb_dat;
	anchor_data node_raw_dat[4];
	uwb_dat node_dat[4];
	uint8_t node_num;
	uint8_t node_list_num = 0;
	nl_uwb(role node_role_) : node_role(node_role_)
	{}
		
	void data_prase(uint8_t* buff_, uint8_t rx_len);
	
};


#endif
