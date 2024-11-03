#include "testTask.h"
#include "MFAC.h"
#include "Board_IMU_Task.h"
uint8_t test_err = 0;
float angle_test = 0;
uint8_t test_u_buf[16] = {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15};
uint8_t test_tu_buf[16] = {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15};
//Motor test_motor = Motor(M2006, &hfdcan1, 0x201);

//MFAC test_mfac = MFAC(0.05F,0.01F,(float*)&test_motor.canInfo.speed);

float u[2];
	float y[2];
	float du;
	float dy;

float reference = 1.0f;                    // ÆÚÍûÊä³ö
void test_task_callback(void const* argument)
{
//	PidParam test_pid;
//	test_pid.kp = 15;
//	test_pid.ki = 10000;
//	test_pid.kd = 0.02;
//	test_pid.integralErrorMax = 0.01;
//	test_pid.resultMax = Motor::getMotorCurrentLimit(M2006);
//	
//	PidParam test_pid2;
//	test_pid2.kp = 2;
//	test_pid2.ki = 0;
//	test_pid2.kd = 0;
//	test_pid2.integralErrorMax = 0.1f;
//	test_pid2.resultMax = Motor::getMotorSpeedLimit(M2006);
//	
//	test_motor.pidInner.paramPtr = &test_pid;
//	test_motor.pidOuter.paramPtr = &test_pid2;
//	//test_motor.pidOuter.fbValuePtr[0] = &board_imu.altitude_data.imuAngle[2];
//	test_motor.pidOuter.fbValuePtr[0] = &test_motor.canInfo.totalAngle_f;
	
	//usart_port_init(921600, &huart1, test_u_buf, 16);
	
	
	for (;;)
	{
		//USB_printf("UAV!%0.2f\n", sysTimer_getTimeS());
		static float scnt = 0.0f;

//		scnt += 0.01f;

//		if(scnt >= 360.0f)
//			scnt = 0.0f;

//		float v1 = scnt;
//		float v2 = sin((double)scnt / 180 * 3.14159) * 180 + 180;
//		float v3 = sin((double)(scnt + 120) / 180 * 3.14159) * 180 + 180;
//		float v4 = sin((double)(scnt + 240) / 180 * 3.14159) * 180 + 180;

//		// Call the function to store the data in the buffer
//		vofa_send_data(0, board_imu.altitude_data.imuAngle[0]);
//		vofa_send_data(1, board_imu.altitude_data.imuAngle[1]);
//		vofa_send_data(2, board_imu.altitude_data.imuAngle[2]);
//		//vofa_send_data(3, v4);

//		// Call the function to send the frame tail
//		vofa_sendframetail();
		//USB_printf("UAV!\n");
		osDelay(1);
		
	}
}


void testTask::init()
{
	//usart_port_init(921600, &huart1, test_u_buf, 16);
}

//testTask my_testTask = testTask();