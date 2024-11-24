#include "Chassis_task.h"
#include "sbus.h"
#include "Board_IMU_Task.h"



#if UAV_CHASSIS_IF
DJI_Motor motor1 = DJI_Motor(CAN1, 0x201, DJI_M2006);
DJI_Motor motor2 = DJI_Motor(CAN2, 0x202, DJI_M2006);
DJI_Motor motor3 = DJI_Motor(CAN2, 0x203, DJI_M2006);
DJI_Motor motor4 = DJI_Motor(CAN2, 0x204, DJI_M2006);
LK_Motor test_m = LK_Motor(CAN2, 0X141);
DM_Motor test_dm = DM_Motor(0x0B, 0x1B, CAN1);



PID_Ctrl pid1 = PID_Ctrl(5,0,0,0,motor1.getCurrentLimit(),&motor1.canInfo.speed_dps);
PID_Ctrl pid2 = PID_Ctrl(5,0,0,0,motor2.getCurrentLimit(),&motor2.canInfo.speed_dps);
PID_Ctrl pid3 = PID_Ctrl(5,0,0,0,motor3.getCurrentLimit(),&motor3.canInfo.speed_dps);
PID_Ctrl pid4 = PID_Ctrl(5,0,0,0,motor4.getCurrentLimit(),&motor4.canInfo.speed_dps);
PID_Ctrl pid5 = PID_Ctrl(5,0,0,0,motor1.getCurrentLimit(),&motor1.canInfo.total_angle_f);
PID_Ctrl pid6 = PID_Ctrl(5,0,0,0,motor2.getCurrentLimit(),&motor2.canInfo.total_angle_f);
PID_Ctrl pid7 = PID_Ctrl(5,0,0,0,motor3.getCurrentLimit(),&motor3.canInfo.total_angle_f);
PID_Ctrl pid8 = PID_Ctrl(5,0,0,0,motor4.getCurrentLimit(),&motor4.canInfo.total_angle_f);
Chassis uav_chassis = Chassis();
#endif
uint32_t Chassis_Task_Buff[CHASSIS_TASK_SIZE];


float motor_angle;
void ChassisTask(const void *argument)
{
#if UAV_CHASSIS_IF
	
	
	
	
	test_dm.saveZero();
    while (1)
    {
		for (uint8_t i = 0; i < 4; i++)
		{
			uav_chassis.motors[i]->setPosition(1500);
		}
		motor_angle = test_dm.canInfo.pos_dps;
		test_m.cmd(LK_Current, 1000);
		test_dm.mitCtrl(1,0,1,0.02f,0);

        osDelay(2);
    }
#endif
}



Chassis::Chassis() : RTOS_Task(ChassisTask, osPriorityNormal, CHASSIS_TASK_SIZE, Chassis_Task_Buff)
{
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
	motors[i]->setSpeedController(motorsPID[i]);
	motors[i]->setAngleController(angPID[i]);
	
	i++;
	
	//motors[i] = new DJI_Motor(CAN1, 0x201+i, DJI_M2006);
	//motorsPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.speed_dps);
	//angPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.total_angle_f);
	motors[i]->setSpeedController(motorsPID[i]);
	motors[i]->setAngleController(angPID[i]);
	
	i++;
	
	//motors[i] = new DJI_Motor(CAN1, 0x201+i, DJI_M2006);
	//motorsPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.speed_dps);
	//angPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.total_angle_f);
	motors[i]->setSpeedController(motorsPID[i]);
	motors[i]->setAngleController(angPID[i]);
}

void Chassis::taskInit()
{
//	uint8_t i = 0;
//    
//	motors[i] = new DJI_Motor(CAN1, 0x201+i, DJI_M2006);
//	motorsPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.speed_dps);
//	motors[i]->setSpeedController(motorsPID[i]);
//    
//	i++;
//	
//	motors[i] = new DJI_Motor(CAN1, 0x201+i, DJI_M2006);
//	motorsPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.speed_dps);
//	motors[i]->setSpeedController(motorsPID[i]);
//	
//	i++;
//	
//	motors[i] = new DJI_Motor(CAN1, 0x201+i, DJI_M2006);
//	motorsPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.speed_dps);
//	motors[i]->setSpeedController(motorsPID[i]);
//	
//	i++;
//	
//	motors[i] = new DJI_Motor(CAN1, 0x201+i, DJI_M2006);
//	motorsPID[i] = new PID_Ctrl(5,0,0,0,motors[i]->getCurrentLimit(),&motors[i]->motorCanRx->canInfo.speed_dps);
//	motors[i]->setSpeedController(motorsPID[i]);
//	motor1.setMsg();
//	motor2.setMsg();
//	motor3.setMsg();
//	motor4.setMsg();
}
