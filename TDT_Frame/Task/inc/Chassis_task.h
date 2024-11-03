#ifndef _CHASSIS_TASK_H
#define _CHASSIS_TASK_H

#include "board.h"
#include "RTOS_Task.h"
#include "motor.h"
#include "Pid.h"
#include "MicoFlow.h"
#include "files_manager.h"



#define CHASSIS_TASK_SIZE 2048
#define CHASSIS_WHEEL_R (float)0.0375
#define CHASSIS_RX		(float)0.129
#define CHASSIS_RY      (float)0.198
#define CHASSIS_SPD_FACTOR  (float)CHASSIS_WHEEL_R*3.14/(36*30)
#define CHASSIS_ANG_FACTOR	(float)CHASSIS_WHEEL_R*3.14/(36*180)
#define LIFT_ACCE_ERR 100	
#define LIFT_MAX_POS 21000
#define LIFT_PUT_POS 11300

#define LIFT_GET_POS 300
#define LIFT_GET_POS2 10000
#define LIFT_GET_POS3 18600
#define LIFT_YAW_GET 170
#define LIFT_YAW_PUT 52.5
#define CATCHER_LET_GO_ANG 140
#define CATCHER_CATCH_ANG 170

#define CARRYER_FIRST 170
#define CARRYER_SECOND 85
#define CARRYER_THIRD 0

#define SERVO_ANG_TIM_FACTOR 350
#define MAX_WAIT_TIM 500

/**
 * front        ^
 * 		motor4    motor1
 * 			  \   /
 * 			    x
 * 			  /   \
 *      motor3    motor2
 * id of motorX 0x20X
 * 
 * 
*/

typedef enum
{
	stop,
	spd,
	angle
}Chassis_Mode;
typedef enum
{
	idel,
	get,
	put
}Lift_Mode;


class Chassis : public RTOS_Task
{
public:

	float wheels_spd[4];
	float motor_spd_radps[4];
	float motor_spd_rpm[4];
	float motor_angle[4];
	float servo_ang[4];


	float target_yaw;
	Motor chassis_motor[4] = {Motor(M2006, &hfdcan1, 0x201), Motor(M2006, &hfdcan1, 0x202), Motor(M2006, &hfdcan1, 0x203), Motor(M2006, &hfdcan1, 0x204)};
	Motor lift_motor = Motor(M2006, &hfdcan1, 0x205);
	PidParam motor_inner;
	PidParam motor_outer;
	PidParam lift_motor_inner;
	PidParam lift_motor_outer;
	PidParam yaw_pid;
	Pid yaw_ctrl;
	PidParam yaw_inner_pid;
	Pid yaw_inner_ctrl;

	vec3D motor_speed;
	
	vec3D sensor_speed;
	vec3D real_spd;
	vec3D calc_pos_ENU;
		
	float lift_motor_zero = 0;
	float lift_target = 0;
	float lift_position;
	uint8_t lift_cali_ok = 0;
	uint8_t lift_get_num = 0;
	uint8_t lift_put_num = 0;
	float carryer_ang[3] = {CARRYER_FIRST, CARRYER_SECOND, CARRYER_THIRD};
	float put_pos[3] = {LIFT_GET_POS3, LIFT_GET_POS2, LIFT_GET_POS};
	void lift_put();
	void lift_get();
	Lift_Mode lift_mod = idel;
	//uint8_t lift_finished_if = 1;
	file get_hgt = file("get_hgt");
	float get_height = 0;
	Chassis_Mode chassisMod;
	Chassis();
	void Init();
	void Observer();
	void chassis_spd(float x, float y, float z);
	void chassis_move(float x, float y, float z);
	void chassis_stop();
	void motor_update();
	float setServoAng(uint8_t id, float ang);
	float getServoAng(uint8_t id);
	void lift_cali();
	

	
};

#endif
