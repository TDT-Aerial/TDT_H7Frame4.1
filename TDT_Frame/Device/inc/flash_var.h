#ifndef _FLASH_VAR_H
#define _FLASH_VAR_H

#include "board.h"
#include "Line.h"

/*错误代码*/
/*
#define OSPI_W25Qxx_OK                      0       // W25Qxx初始化正常
#define W25Qxx_ERROR_INIT                   -1      // 初始化错误
#define W25Qxx_ERROR_WriteEnable            -2      // 写使能错误
#define W25Qxx_ERROR_AUTOPOLLING            -3      // 自动轮询失败
#define W25Qxx_ERROR_Erase                  -4      // 擦除错误
#define W25Qxx_ERROR_TRANSMIT               -5      // 传输错误
#define W25Qxx_ERROR_MemoryMapped           -6      // 地址映射错误
*/
#define FLASH_ADDR_CONFLICT 				-7		//地址冲突错误
/**/
class flash_data
{

public:
	static void flash_init();
	static Line<flash_data*> addr_list; // 地址列表
	static int8_t flash_state;

public:
	int8_t state;
	uint8_t *dat_buff;
	uint32_t dat_addr;
	uint16_t dat_size;
	flash_data(uint32_t addr, uint16_t size);
	flash_data(uint8_t* local_addr, uint32_t addr, uint16_t size);
	~flash_data(){};
	int8_t write_dat(uint8_t *buff);
	uint8_t *read_dat();
	void reset_space(uint32_t addr, uint16_t size);
	// private:
	//	void flash_test();
};

#endif
