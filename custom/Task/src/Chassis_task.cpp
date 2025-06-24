#include "Chassis_task.h"
#include "sbus.h"
#include "Board_IMU_Task.h"
#include "AdvancedPID_Controller.h"


#if UAV_CHASSIS_IF
DJI_Motor motor1 = DJI_Motor(CAN1, 0x202, DJI_M2006);
DJI_Motor motor2 = DJI_Motor(CAN2, 0x205, DJI_M2006);
DJI_Motor motor3 = DJI_Motor(CAN2, 0x203, DJI_M2006);
DJI_Motor motor4 = DJI_Motor(CAN2, 0x204, DJI_M2006);
LK_Motor test_m = LK_Motor(CAN2, 0X141);
DM_Motor test_dm = DM_Motor(0x0B, 0x1B, CAN1);



Advanced_PID pid5 = Advanced_PID(&motor1.canInfo.total_angle_f);

PID_Ctrl pid1 = PID_Ctrl(3,0,0.025f,0.001f,motor1.getCurrentLimit(),&motor1.canInfo.speed_dps);
PID_Ctrl pid2 = PID_Ctrl(5,0,0,0,motor2.getCurrentLimit(),&motor2.canInfo.speed_dps);
PID_Ctrl pid3 = PID_Ctrl(5,0,0,0,motor3.getCurrentLimit(),&motor3.canInfo.speed_dps);
PID_Ctrl pid4 = PID_Ctrl(5,0,0,0,motor4.getCurrentLimit(),&motor4.canInfo.speed_dps);
//PID_Ctrl pid5 = PID_Ctrl(5,0,0,0,motor1.getCurrentLimit(),&motor1.canInfo.total_angle_f);
PID_Ctrl pid6 = PID_Ctrl(5,0,0,0,motor2.getSpeedLimit(),&motor2.canInfo.total_angle_f);
PID_Ctrl pid7 = PID_Ctrl(5,0,0,0,motor3.getCurrentLimit(),&motor3.canInfo.total_angle_f);
PID_Ctrl pid8 = PID_Ctrl(5,0,0,0,motor4.getCurrentLimit(),&motor4.canInfo.total_angle_f);
BasePidParam pid5_base = {5,0,0.02,0.1f,(float)motor1.getSpeedLimit()*60};
Chassis uav_chassis = Chassis();
#endif
uint32_t Chassis_Task_Buff[CHASSIS_TASK_SIZE];
Cycle task_timer;
float test_err_m;
float motor_angle = 0;
float spd_test = 20000;
float test_Ff = 0;
float d_t_task;
float raw_rpm;
float f_rpm;
void ChassisTask(const void *argument)
{
#if UAV_CHASSIS_IF
	
	
	
//	
//	test_dm.saveZero();
	osDelay(100);
	motor_angle = motor1.canInfo.total_angle_f;
    while (1)
    {
		
//		static uint8_t dir = 1;
//		if (spd_test > 90000)
//		{
//			dir = 0;
//		}
//		if (spd_test < -90000)
//		{
//			dir = 1;
//		}
		
		if (H7_ctrBoard.deforceFlag == 0)
		{
			d_t_task = (float)task_timer.get_Cycle()/1e6f;
			motor_angle += spd_test*d_t_task;
			spd_test = 30000*(sinf(sysTimer_getTimeS()*6.28/(30)) + sinf(sysTimer_getTimeS()*6.28/(10)) + sinf(sysTimer_getTimeS()*6.28/(1)));
		}
		else
		{
			motor_angle = motor1.canInfo.total_angle_f;
		}
////		for (uint8_t i = 0; i < 1; i++)
////		{
		test_Ff = spd_test;
		test_err_m = pid5.err;
		uav_chassis.motors[0]->setPosition(motor_angle);
		raw_rpm = (float)uav_chassis.motors[0]->canInfo.raw_speed/6;
		f_rpm = uav_chassis.motors[0]->canInfo.speed_dps;
//		}
//		motor_angle = test_dm.canInfo.pos_dps;
//		test_m.cmd(LK_Current, 1000);
//		test_dm.mitCtrl(1,0,1,0.02f,0);
		
		
        osDelay(2);
    }
#endif
}



Chassis::Chassis() : RTOS_Task(ChassisTask, osPriorityNormal, CHASSIS_TASK_SIZE, Chassis_Task_Buff)
{
#if UAV_CHASSIS_IF
	uint8_t i = 0;
	motors[0] = &motor1;
	motors[1] = &motor2;
	motors[2] = &motor3;
	motors[3] = &motor4;
//    
	
	
	motorsPID[0] = &pid1;
	motorsPID[1] = &pid2;
	motorsPID[2] = &pid3;
	motorsPID[3] = &pid4;
	
	
	pid5.setFfValueArray(&test_Ff,1);
	pid5.setBasePidArray(&pid5_base, 1);
	pid5.setParamIndex(0);
	angPID[0] = &pid5;
	angPID[1] = &pid6;
	angPID[2] = &pid7;
	angPID[3] = &pid8;
	
	//motors[i] = new DJI_Motor(CAN1, 0x201+i, DJI_M2006);
	//motorsPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.speed_dps);
	//angPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.total_angle_f);
	motors[i]->setSpeedController(motorsPID[i]);
	motors[i]->setAngleController(angPID[i]);
    
	i++;
	
	//motors[i] = new DJI_Motor(CAN1, 0x201+i, DJI_M2006);
	//motorsPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.speed_dps);
	//angPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.total_angle_f);
//	motors[i]->setSpeedController(motorsPID[i]);
//	motors[i]->setAngleController(angPID[i]);
//	
//	i++;
//	
//	//motors[i] = new DJI_Motor(CAN1, 0x201+i, DJI_M2006);
//	//motorsPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.speed_dps);
//	//angPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.total_angle_f);
//	motors[i]->setSpeedController(motorsPID[i]);
//	motors[i]->setAngleController(angPID[i]);
//	
//	i++;
//	
//	//motors[i] = new DJI_Motor(CAN1, 0x201+i, DJI_M2006);
//	//motorsPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.speed_dps);
//	//angPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.total_angle_f);
//	motors[i]->setSpeedController(motorsPID[i]);
//	motors[i]->setAngleController(angPID[i]);
#endif
}

void Chassis::taskInit()
{

}
