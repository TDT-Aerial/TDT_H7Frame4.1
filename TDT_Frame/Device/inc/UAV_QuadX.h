#ifndef UAV_QUADX_H
#define UAV_QUADX_H

#include "board.h"
#include "RTOS_Task.h"
#include "Board_IMU_Task.h"
#include "sbus.h"
#include "led_task.h"
#include "pid.h"

#include "MicoFlow.h"


#define UAV_TASK_BUFF_SIZE 512
#define HIGH_THR 2000
#define LOW_THR 1049
#define UAV_START_WITH_CALI 0




void UAV_TaskEntry(const void* arguments);




typedef enum
{
    init,
    motor_cali,
    stab,
	alt,
	pos
}UAV_Mode;


typedef struct 
{
   vec3D ang;
   vec3D pos;
   vec3D vel_ang;
   vec3D vel_pos;
   vec3D acc_ang;
   vec3D acc_pos;
   float q[4];
}UAV_AHRS;

typedef struct 
{
    float ele;
    float ail;
    float thr;
    float rub;
}UAV_Remoter;


class UAV_QuadX : public RTOS_Task
{
private:

    uint32_t UAV_Task_Buff[UAV_TASK_BUFF_SIZE];
    float motor_output[4];
public:
#if UAV_START_WITH_CALI
    UAV_Mode UAV_Mod = motor_cali;
#else
    UAV_Mode UAV_Mod = init;
#endif
    UAV_AHRS uav_local_position;
    UAV_AHRS uav_local_position_target;
    UAV_Remoter remoter;

    PidParam pit_pid;
    PidParam roll_pid;
    PidParam yaw_pid;
    PidParam v_pit_pid;
    PidParam v_roll_pid;
    PidParam v_yaw_pid;

    Pid pit_ctrl;
    Pid roll_ctrl;
    Pid yaw_ctrl;
    Pid v_pit_ctrl;
    Pid v_roll_ctrl;
    Pid v_yaw_ctrl;
	
	PidParam x_pid;
	PidParam y_pid;
	PidParam z_pid;
	PidParam v_x_pid;
	PidParam v_y_pid;
	
	
	Pid x_ctrl;
	Pid y_ctrl;
	Pid z_ctrl;
	Pid v_x_ctrl;
	Pid v_y_ctrl;
	



    UAV_QuadX() : RTOS_Task(UAV_TaskEntry, osPriorityHigh,UAV_TASK_BUFF_SIZE,UAV_Task_Buff){}
    void UAV_Init();
    void UAV_Observer();
    void UAV_Start();
    void UAV_MotorCali();
    void UAV_CtrlCalc(float u_r, float u_p, float u_y, float u_z);
    void UAV_Output();
    void UAV_RemoterRecv();
	void UAV_V_Ang_Ctrl();
	void UAV_Ang_Ctrl();
	void UAV_Hgt_Ctrl();
    
};


#endif
