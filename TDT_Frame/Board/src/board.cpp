/**
 * @brief :主控
 * @note :用于实例化主控本体，作为最核心的类，表示主控所有状态
 * 各种任务/外设 -->>主控类 -->>led_task
 * @anchor :杨沛璠
 * @date :2024.07.17
*/
#include "board.h"
#include "RTOS_Task.h"
#include "flash_var.h"
//#include "MahonyAHRS.h"
#include "frame_can.h"
#include "sbus.h"
#include "CAN_Motor.h"
#include "OLED.h"
#include "frame_can.h"


board H7_ctrBoard = board();	//实例化主控对象
FloatLable run_time = FloatLable({30,0}, "T:",&H7_ctrBoard.sysTickTime,6,1);
BinLable onForceFlag = BinLable({0,0}, "D_f", &H7_ctrBoard.deforceFlag);
#if UAV_ERR_HANDLER
RTOS_Task boardErrHandleTask = RTOS_Task(boardErrHandleTask_Entry, osPriorityError,1024);

void boardErrHandleTask_Entry(void const* argument)
{
	
	//osMessageQDef(board_err_quene_t, 16, uint8_t);
	
	uint32_t quene_length;
	for (;;)
	{
		osEvent err_QueneEvent;		
		err_QueneEvent = osMessageGet(H7_ctrBoard.board_err_quene, 100);
		if (err_QueneEvent.status == osEventMessage)
		{			
			H7_ctrBoard.board_state_err = err_QueneEvent.value.v;
		}
		

		osDelay(1);
	}
	
}
#endif

/// @brief Set board Error Code When an Error Occurs
/// @param err_code 
/// @return 
uint8_t board::setBoardErr(uint8_t err_code)
{


	static uint8_t last_code;
	if (err_code == last_code)
	{
		return 0;
	}
	last_code = err_code;
	if (err_code != BOARD_OK)
	{
#if UAV_ERR_HANDLER
		if (osMessagePut(H7_ctrBoard.board_err_quene, err_code, 1) == osOK)
		{
			return 1;
		}
#else
		return 1;
#endif
	}
	return 0;

}




/**
 * @brief :一些外设的初始化
*/
void board::init()
{
#if UAV_ERR_HANDLER
	osMessageQDef_t board_err_quene_t = {16,sizeof(uint8_t),NULL,NULL};
	H7_ctrBoard.board_err_quene = osMessageCreate(&board_err_quene_t, NULL);
#endif
	can_tx_init();
	basePage.addGraphics(&run_time);
	basePage.addGraphics(&onForceFlag);
	BSP_Buzzer_Init();				//蜂鸣器初始化
	can_bsp_init();					//CAN初始化
	board_rc.rc_init();

	while (this->board_state != BOARD_OK)
	{
		HAL_IWDG_Refresh(&hiwdg1); // feed the iwdg
		osDelay(1);
	}
	this->initOk = 1;
	
}


//void* operator new(std::size_t size) {
//    void* ptr = pvPortMalloc(size);
//    if (!ptr) {
//        //Error_Handler();
//    }
//    return ptr;
//}


//void operator delete(void* ptr) noexcept {
//    vPortFree(ptr);
//}

/**
 * @brief :挂起所有任务
 * 
*/
void board::suspendAllTasks()
{
	osThreadSuspendAll();
}


/**
 * @brief :恢复所有任务运行
*/
void board::resumeAllTasks()
{
	osThreadResumeAll();
}


/**
 * @brief :获取计时
 * @note :单位us
*/
uint64_t Cycle::get_Cycle()
{
	uint64_t last_tim = this->last_cycle_tim;
	this->last_cycle_tim = sysTimer_getHalTimeUs();
	return this->last_cycle_tim - last_tim;
}