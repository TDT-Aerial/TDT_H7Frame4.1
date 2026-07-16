#include "testTask.h"
#include "MFAC.h"
#include "Board_IMU_Task.h"
#include "OLED.h"
#include "CAN_Motor.h"
#include "Robolink_Port.h"
#include "AdvancedPID_Controller.h"

DM_Motor test_dm = DM_Motor(0x03,0x02,CAN1);
YPF_Motor test_mo = YPF_Motor(CAN1, 0X100);
uint8_t can_noise[8] = {0xA5,0xA5,0xA5,0xA5,0xA5,0xA5,0xA5,0xA5};
uint32_t test_task_buf[TEST_TASK_SIZE];
Advanced_PID wheel_inner_pid = Advanced_PID(&test_mo.fb_speed);
BasePidParam wheel_inner_pid_param = {0.4,0,0,0,(float)5};
Advanced_PID wheel_outer_pid = Advanced_PID(&test_mo.total_angle);
BasePidParam wheel_outer_pid_param = {0.5,25,0.005,0.1f,(float)20};
float target = 10;
uint8_t low_flag;
void test_task_callback(void const* argument)
{
	wheel_inner_pid.setBasePidArray(&wheel_inner_pid_param,1);
	wheel_inner_pid.setParamIndex(0,0,0,0);
	test_mo.speedController = &wheel_inner_pid;
	wheel_outer_pid.setBasePidArray(&wheel_outer_pid_param,1);
	wheel_outer_pid.setParamIndex(0,0,0,0);
	test_mo.angleController = &wheel_outer_pid;
	for (;;)
	{
		//test_mo.setCurrent(0.03);
//		if (low_flag == 0)
//		{
//			target+=0.01f;
//			if (target > 250)
//			{
//				target = 250;
//				low_flag = 1;
//			}
//		}
//		else
//		{
//			target-=0.1f;
//			if (target < 10)
//			{
//				target = 10;
//				//low_flag = 1;
//			}
//		}
//		can_send(&hfdcan1, 0x102, can_noise, 8);
//		can_send(&hfdcan1, 0x102, can_noise, 8);
//		can_send(&hfdcan1, 0x102, can_noise, 8);
//		can_send(&hfdcan1, 0x102, can_noise, 8);
//		can_send(&hfdcan1, 0x102, can_noise, 8);
		//target = 3.14;
		//target = 180*sin(sysTimer_getTimeS()*3.14*2);
		//test_mo.setCurrent(target);
		//test_mo.setSpeed(target);
		test_mo.setPosition(target);
		target+=1.0f;
		//test_mo.setCurrent(0.5);
		//test_mo.setCurrent(target);
		osDelay(1);
	}
}


void testTask::init()
{
	//usart_port_init(921600, &huart1, test_u_buf, 16);
}

testTask my_testTask = testTask();