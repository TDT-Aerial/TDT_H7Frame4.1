/**
 * @brief :H7主控W25Q64 flash 调用库
 * @date :24.05.02
 * @author :杨沛璠
 * @note History:
 * 		25.05.02 首次完成
 * @note :因为已经采用FATFS文件操纵系统，所以该文件废用
*/
#include "flash_var.h"

Line<flash_data*> flash_data::addr_list;
int8_t flash_data::flash_state;


/**
 * @brief :flash初始化
*/
void flash_data::flash_init()
{
	H7_ctrBoard.board_state |= BOARD_FLASH_INIT;
	flash_data::flash_state = OSPI_W25Qxx_Init();
	H7_ctrBoard.board_state -= BOARD_FLASH_INIT;
	H7_ctrBoard.board_state_err = -flash_data::flash_state;
}


/**
 * @brief :flash数据对象构造函数
 * @param addr:数据对象在FLASH中的地址 、
 * @param size:数据大小
 * @param local_addr:数据的本地地址 在存在本地镜像的时候用于输入本地镜像指针
*/
flash_data::flash_data(uint32_t addr, uint16_t size)
{
	dat_addr = addr;
	dat_size = size;
	dat_buff = new uint8_t[size];
	
	//地址查重
	if (flash_data::addr_list.length)
	{
		Node<flash_data*>* ptr = flash_data::addr_list.m_start;
		
		for (uint32_t a = 0; a < flash_data::addr_list.length; a++)
		{
			if ((ptr->m_next->m_value->dat_addr <= addr) && (ptr->m_next->m_value->dat_addr + ptr->m_next->m_value->dat_size  >= addr))
			{
				state = FLASH_ADDR_CONFLICT;
				break;
			}
			if (ptr->m_next != NULL) ptr = ptr->m_next;
			else break;
		}
		
	}
	//初始化正确则加入队列
	if (state == 0)
	{
		flash_data::addr_list.append(this);
		read_dat();
	}
}



flash_data::flash_data(uint8_t* local_addr, uint32_t addr, uint16_t size)
{
	dat_addr = addr;
	dat_size = size;
	dat_buff = local_addr;
	
	//地址查重
	if (flash_data::addr_list.length)
	{
		Node<flash_data*>* ptr = flash_data::addr_list.m_start;
		
		for (uint32_t a = 0; a < flash_data::addr_list.length; a++)
		{
			if ((ptr->m_next->m_value->dat_addr <= addr) && (ptr->m_next->m_value->dat_addr + ptr->m_next->m_value->dat_size  >= addr))
			{
				state = FLASH_ADDR_CONFLICT;
				break;
			}
			if (ptr->m_next != NULL) ptr = ptr->m_next;
			else break;
		}
		
	}
	//初始化正确则加入队列
	if (state == 0)
	{
		flash_data::addr_list.append(this);
		read_dat();
	}

	
}


int8_t flash_data::write_dat(uint8_t* buff)
{
	H7_ctrBoard.board_state |= BOARD_FLASH_ERASE;
	OSPI_W25Qxx_ChipErase();
	H7_ctrBoard.board_state -= BOARD_FLASH_ERASE;
	Node<flash_data*>* ptr = flash_data::addr_list.m_start;
	state = OSPI_W25Qxx_WriteBuffer(buff, dat_addr, dat_size);
	for (uint32_t a = 0; a < flash_data::addr_list.length; a++)
	{
		state = OSPI_W25Qxx_WriteBuffer(ptr->m_value->dat_buff, ptr->m_value->dat_addr, ptr->m_value->dat_size);
		
		if (ptr->m_next != NULL) ptr = ptr->m_next;
		else break;
	}
	
	return state;
}


uint8_t* flash_data::read_dat()
{
	state = OSPI_W25Qxx_ReadBuffer(dat_buff, dat_addr, dat_size);
	flash_state = state;
	return dat_buff;
}


