#include "IMU_Task.h"



void IMU_Task_Entry(void const *argument)
{
	for(;;)
	{
	}
}

imu_calc::imu_calc() : RTOS_Task(IMU_Task_Entry, osPriorityNormal, 256, static_task)
{
}