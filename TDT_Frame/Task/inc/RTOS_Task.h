#ifndef _RTOS_TASK_H
#define _RTOS_TASK_H

#include "board.h"


class RTOS_Task
{
public:
	static RTOS_Task* taskList[MAX_TASK_NUM];
	static uint8_t task_num;
	typedef enum
	{
		dynamic_task,	//动态任务
		static_task		//静态任务
	}task_type;	//任务类型
	task_type taskType;
	
	//RTOS所需变量
	char task_name[15];
	osThreadDef_t task;
	uint16_t BufferSize;
	osThreadId TaskHandle;					
	uint32_t* TaskBuffer;				
	osStaticThreadDef_t TaskControlBlock;
	static void allTasksInit();
	
public:
	RTOS_Task(os_pthread pthread, osPriority tpritority, uint16_t BufferSize_, task_type taskType_ = dynamic_task);
	RTOS_Task(os_pthread pthread, osPriority tpritority, uint16_t BufferSize_, uint32_t* buffer_addr);

	~RTOS_Task();

	
	virtual void taskInit(){return;}
	void taskStart(){TaskHandle = osThreadCreate(&task, NULL);}
	void taskSuspend();
	void taskResume();
};




#endif
/***/