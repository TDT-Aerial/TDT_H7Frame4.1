#ifndef _CHASSIS_TASK_H
#define _CHASSIS_TASK_H

#include "board.h"
#include "RTOS_Task.h"
#include "MicoFlow.h"
#include "CAN_Motor.h"
#include "PID_Controller.h"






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
	Chassis();
	void taskInit() override;
	DJI_Motor *motors[4];
	PID_Ctrl *motorsPID[4];
	PID_Ctrl *angPID[4];

	
};

#endif
