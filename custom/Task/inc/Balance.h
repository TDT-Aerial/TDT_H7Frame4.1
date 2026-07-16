#ifndef _BALANCE_H
#define _BALANCE_H

#include "board.h"
#include "RTOS_Task.h"
#include "Robolink_Port.h"


#define BALANCE_TASK_SIZE 512


#define PI 3.14159265							//PI圆周率

#define Diameter  0.029 			
#define Wheel_spacing 0.09596         
#define DIFFERENCE 100

extern uint32_t balance_task_buf[BALANCE_TASK_SIZE];
void balance_task_callback(void const* argument);

typedef enum
{
	bl_spd,
	bl_pos,
	bl_deforce
}balance_mode;

class balanceTask : public RTOS_Task
{
public:
	balance_mode run_mode;

	float out_put_gain = 0.2f;
	
	float Target_x_pose, Target_x_speed=0, Target_angle_x=0.01, Target_z_angle, Target_gyro_z=0;

	float x_pose=0, x_speed=0, angle_x=0, gyro_x=0, angle_z=0, gyro_z=0;
	robo_motor left_m = robo_motor(0);
	robo_motor right_m = robo_motor(1);

	float left_m_out;
	float right_m_out;
	uint8_t m_ctrl_index = 0;
	
	balanceTask() : RTOS_Task(balance_task_callback, osPriorityNormal, BALANCE_TASK_SIZE, balance_task_buf){};
	void taskInit() override{}
	void update();
	
};
extern balanceTask bl_task;

#endif
