#include "RTOS_Task.h"
#include <stdio.h>

uint8_t RTOS_Task::task_num;
RTOS_Task* RTOS_Task::taskList[MAX_TASK_NUM] = {NULL};
/**
 * @brief :FreeRtos任务注册
 * @param pthread:任务回调函数   void taskEntry(void const* argument)
 * @param tpritority:任务优先级
 * 						/osPriorityRealtime
 * 						/osPriorityAboveNormal
 *						/osPriorityBelowNormal
 *						/osPriorityError
 *						/osPriorityHigh
 *						/osPriorityIdle
 *						/osPriorityLow
 *						/osPriorityNormal
 *						/osPriorityRealtime
 * @param BufferSize_:任务堆栈大小
 * @param task_type:任务类型 staitc_task 静态任务/dynamic 动态任务
 * @param buffer_addr:堆栈数组指针
 * @note ：本构造函数用于生成堆栈较大的静态任务，因为当堆栈较大时new可能导致死机
 * @note ：
 * 		1.当堆栈大小超过512字的时候不能使用自动生成堆栈空间的构造函数，需要先定义一个数组再传入"buffer_addr"，否则会导致死机
 * 		2.静态任务的堆栈以及控制块是在初始化的时候就划定的，而动态任务则会动态分配
 *
 */
RTOS_Task::RTOS_Task(os_pthread pthread, osPriority tpritority, uint16_t BufferSize_, task_type taskType_)
{
	taskType = taskType_;
	BufferSize = BufferSize_;

	sprintf(task_name, "task%011d", task_num); // 生成任务名

	if (taskType == dynamic_task)
	{
		//osThreadDef(task, pthread, tpritority, 0, BufferSize);
		task.pthread = pthread;
		task.tpriority = tpritority;
		task.instances = 0;
		task.stacksize = BufferSize;
		memcpy(task.name, task_name, 15);

		TaskHandle = osThreadCreate(&task, NULL);
	}
	else
	{

		TaskBuffer = new uint32_t(BufferSize); //为数组赋予空间
		task.pthread = pthread;
		task.tpriority = tpritority;
		task.instances = 0;
		task.stacksize = BufferSize;
		memcpy(task.name, task_name, 15);
		task.buffer = TaskBuffer;
		task.controlblock = &TaskControlBlock;
		TaskHandle = osThreadCreate(&task, NULL);
	}
//	if (task_num == 0)
//	{
//		taskList = (RTOS_Task**)malloc(sizeof(RTOS_Task*));
//	}
//	else
//	{
//		taskList = (RTOS_Task**)realloc(taskList, sizeof(RTOS_Task*)*(task_num + 1));
//	}
	taskList[task_num] = this;
	task_num++;
}

RTOS_Task::RTOS_Task(os_pthread pthread, osPriority tpritority, uint16_t BufferSize_, uint32_t *buffer_addr)
{
	taskType = static_task;
	BufferSize = BufferSize_;
	TaskBuffer = buffer_addr;

	sprintf(task_name, "task%011d", task_num);
	TaskBuffer = new uint32_t(BufferSize); //为数组赋予空间
	task.pthread = pthread;
	task.tpriority = tpritority;
	task.instances = 0;
	task.stacksize = BufferSize;
	memcpy(task.name, task_name, 15);

	TaskHandle = osThreadCreate(&task, NULL);
//	if (task_num == 0)
//	{
//		taskList = (RTOS_Task**)malloc(sizeof(RTOS_Task*));
//	}
//	else
//	{
//		taskList = (RTOS_Task**)realloc(taskList, sizeof(RTOS_Task*)*(task_num + 1));
//	}
	taskList[task_num] = this;
	task_num++;
}

/**
 * @brief :删除任务
 */
RTOS_Task::~RTOS_Task()
{
	osThreadTerminate(this->TaskHandle);
	
}

/**
 * @brief :任务挂起
 */
void RTOS_Task::taskSuspend()
{
	osThreadSuspend(this->TaskHandle);
}

/**
 * @brief :任务恢复
 */
void RTOS_Task::taskResume()
{
	osThreadResume(this->TaskHandle);
}


/**
 * @brief :执行默认初始化程序
 * @note :如果在RTOS中使用new方法会占用任务的堆栈，所有在这个函数中
 * 			我们使用这个函数对所有任务的变量进行初始化，当然，执行的
 * 			初始化需要额外定义在回调函数死循环前开始执行
*/
void RTOS_Task::allTasksInit()
{
	
	for (uint8_t i = 0; i < RTOS_Task::task_num; i++)
	{
//		taskList[i]->taskStart();
//		HAL_IWDG_Refresh(&hiwdg1); // feed the iwdg
		taskList[i]->taskInit();
	}
}