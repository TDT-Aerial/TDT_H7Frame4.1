#ifndef _TESTTASK_H
#define _TESTTASK_H

#include "board.h"
#include "motor.h"
#include "RTOS_Task.h"
//#include "flash_var.h"
//#include "MahonyAHRS.h"
//#include "frame_can.h"
//#include "sbus.h"
#define TEST_TASK_SIZE 512
void test_task_callback(void const* argument);

class testTask : public RTOS_Task
{
public:
	testTask() : RTOS_Task(test_task_callback, osPriorityNormal, TEST_TASK_SIZE){init();};
	void init();
};


#endif
