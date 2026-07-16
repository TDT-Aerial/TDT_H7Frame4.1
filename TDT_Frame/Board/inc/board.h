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
#include "i2c.h"


/*C语言外设底层*/
#include "FreeRTOS.h"
#include "queue.h"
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
#include "on_board_power.h"
#include "bsp_user_key.h"
/**/

#include "mavlink.h"
#ifdef __cplusplus
}
#endif	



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

//Size of Each RTOS Task
#define MAX_TASK_NUM 							20
//FRAME TASKS
#define LED_TASK_BUF_SIZE						256
#define SBUS_TASK_BUF_SIZE 						512
#define SERIAL_PORT_TASK_SIZE 					128
#define IMU_TASK_SIZE 							1024			
#define FILE_SYSTEM_TASK_SIZE 					4096 // 4K
#define	MOTOR_TASK_SIZE							256
//CUSTOM TASKS
#define TEST_TASK_SIZE 							512
#define CHASSIS_TASK_SIZE 						1024
#define UAV_TASK_BUFF_SIZE 						512
#define GUN_TASK_SIZE 							512
#define DART_TASK_SIZE 							1024
#define UAV_GIMBAL_TASK_SIZE 1024

#define BOARD_FS_CLEAN 0
#define REMOTER_USED 0x00
//REMOTER SETTINGS
//CHANNEL SETTIONS FOR SBUS REMOTERS
#define UAV_SBUS_THR_CH 3-1
#define UAV_SBUS_AIL_CH 1-1
#define UAV_SBUS_ELE_CH 2-1
#define UAV_SBUS_RUB_CH 4-1
//CHANNEL SETTINGS FOR DBUS REMOTERS
#define UAV_DBUS_THR_CH 4-1
#define UAV_DBUS_AIL_CH 1-1
#define UAV_DBUS_ELE_CH 2-1
#define UAV_DBUS_RUB_CH 3-1
//CHANNEL SETTINGS FOR OTHER REMOTERS
#define UAV_THR_CH 3-1
#define UAV_AIL_CH 1-1
#define UAV_ELE_CH 2-1
#define UAV_RUB_CH 4-1
//MASS SETTINGS FOR REMOTERS
#define SBUS_HEAD 0X0F
#define SBUS_END 0X00
#define SBUS_MID_VALUE 1024
#define BUFF_SIZE 25
#define SBUS_JOY_SWA_CH 5 - 1
#define SBUS_JOY_SWB_CH 6 - 1
#define SBUS_JOY_SWC_CH 7 - 1
#define SBUS_JOY_SWD_CH 8 - 1
#define SBUS_VRA_CH 5 - 1
#define SBUS_VRB_CH 10 - 1
#define SBUS_MID_DOWN_THREHOLD 600
#define SBUS_MID_UP_THREHOLD 1400
#define SBUS_JOY
#define SBUS_WHEEL_CH 
#define SBUS_DEATH_ZOOM 15
#define SBUS_OUTTIME_THREHOLD 100000//us
//SWITCH FOR MOUDLES
#define UAV_ERR_HANDLER 0
#define UAV_CHASSIS_IF 0 //use the normal chassis mode
#define UAV_QUAD_IF 0       //if use quad mode
#define MICO_FLOW_IF 0
#define OLED_TASK_IF 0
#define DART_TASK_IF 0
#define GUN_TASK_IF 0
#define GIMBAL_TASK_IF 0
//CAN MOTORS
#define MOTOR_OFFLINE_THRESHOLD 10000//us
#define MOTOR_ONFORCE_PERIOD 100
#define MAX_MOTOR_NUM 16

#define HIGH_THR 2000
#define LOW_THR 1010
#define RST_THR 1000
#define LIMIT_MIN_MAX(x,min,max) (x) = (((x)<=(min))?(min):(((x)>=(max))?(max):(x)))
#define DEATH_ZOOM(x,death_zoom) (ABS(x)<death_zoom)?0:x
/**
 * @note :ENU
*/
typedef struct 
{
    float x;//PITCH
    float y;//ROLL
    float z;//YAW
}vec3D;


//void* operator new(std::size_t size);


//void operator delete(void* ptr) noexcept ;



class Cycle
{
private:
	uint32_t last_cycle_tim;
public:
	Cycle(){};
	uint64_t get_Cycle();
	float get_Cycle_S(){return (float)get_Cycle()/1e6f;}
	
};

void boardErrHandleTask_Entry(void const* argument);

class board
{
public:
	uint8_t board_state_err;	//主控错误代码
	uint8_t board_state;		//主控状态
	uint8_t force_reboot;		//强行重启
	uint8_t deforceFlag = REMOTER_USED;		//脱力标识符	0上力/1脱力
	uint8_t initOk = 0;
	float sysTickTime;
	float pw_voltage;
	float can1_tx_freq;
	float can2_tx_freq;
	KeyState board_key;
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

