#ifndef _BOARD_H
#define _BOARD_H


#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "stdlib.h"	

#ifdef __cplusplus
extern "C"
{
#endif


#include "stm32h7xx_hal.h"
#include "main.h"
#include "cmsis_os.h"
#include "adc.h"
#include "dma.h"
#include "fdcan.h"
#include "octospi.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"	
#include "iwdg.h"	

/*C语言外设底层*/
#include "FreeRTOS.h"
#include "fatfs.h"
#include "cmsis_os.h"
#include "ws2812.h"
#include "bsp_buzzer.h"
#include "bsp_user_key.h"
#include "BMI088driver.h"
#include "BMI088Middleware.h"
#include "w25q64.h"
#include "can_bsp.h"
#include "uart_bsp.h"
#include "sysTimer.h"
#include "vofa.h"
/**/


#ifdef __cplusplus
}
#endif	

/*C++框架代码*/
//#include "RTOS_Task.h"
//#include "flash_var.h"
//#include "MahonyAHRS.h"
//#include "frame_can.h"
//#include "sbus.h"

/*****主控级错误代码*****/
#define BOARD_OK 0
#define BOARD_FLASH_ERROR_INIT                   	0x01		// FLASH初始化失败
#define BOARD_FLASH_ERROR_WriteEnable            	0x02      	// FLASH写失能失败
#define BOARD_FLASH_ERROR_AUTOPOLLING            	0x03      	
#define BOARD_FLASH_ERROR_Erase                  	0x04      	// FLASH擦除失败
#define BOARD_FLASH_ERROR_TRANSMIT              	0x05      	// FLASH通信失败
#define BOARD_FLASH_ERROR_MemoryMapped           	0x06      	// FLASH内存映射失败
#define BOARD_IMU_ERROR_INIT_FAIL_OUT_TIME			0x07
#define BOARD_IMU_ERROR_INIT_FAIL_NO_OFFSET			0x08
#define BOARD_CAN_RX_ERROR							0x09
#define BOARD_CAN_TX_ERROR							0x0A
#define BOARD_DEFORCE								0x0B
#define BOARD_FS_INIT_ERR							0x0C
/*****主控状态代码*****/
#define BOARD_INIT_OK  							0x00
#define BOARD_IMU_INIT							0x01
#define BOARD_FLASH_INIT						0x02
#define BOARD_IMU_CALI 							0x04
#define BOARD_FLASH_ERASE						0x08
#define BOARD_FS_INIT							0x0F

#define UAV_THR_CH 3-1
#define UAV_AIL_CH 1-1
#define UAV_ELE_CH 2-1
#define UAV_RUB_CH 4-1

//主控任务、模块开关
#define UAV_CHASSIS_IF 1 //use the normal chassis mode
#define UAV_QUAD_IF 0       //if use quad mode
#define MICO_FLOW_IF 1

#define LIMIT_MIN_MAX(x,min,max) (x) = (((x)<=(min))?(min):(((x)>=(max))?(max):(x)))

/**
 * @note :ENU
*/
typedef struct 
{
    float x;//PITCH
    float y;//ROLL
    float z;//YAW
}vec3D;


class Cycle
{
private:
	uint32_t last_cycle_tim;
public:
	Cycle(){};
	uint64_t get_Cycle();
	
};

void boardErrHandleTask_Entry(void const* argument);

class board
{
public:
	uint8_t board_state_err;	//主控错误代码
	uint8_t board_state;		//主控状态
	uint8_t force_reboot;		//强行重启
	uint8_t deforceFlag = 1;		//脱力标识符	0上力/1脱力
	uint64_t sysTickTime;
	board(){};
	void init();
	void suspendAllTasks();
	void resumeAllTasks();

	//报错代码消息队列
	osMessageQId board_err_quene;
	uint8_t setBoardErr(uint8_t err_code);
	
	

	
		
};


extern board H7_ctrBoard;






#endif

