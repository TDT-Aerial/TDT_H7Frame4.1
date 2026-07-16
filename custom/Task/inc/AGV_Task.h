#ifndef _AGV_TASK_H
#define _AGV_TASK_H

#include "board.h"
#include "RTOS_Task.h"
#include "AK_Motor.h"
#include "PWM_Items.h"
#include "pid.h"
#include "AdvancedPID_Controller.h"

#define AGV_RUD_ALIGN_SPD 5000.0f
#define AGV_TASK_SIZE 1024
#define AGV_PI 3.1415926535f
#define AGV_RUD_RATIO 3.36666666666f
#define AGV_WHEEL_RATIO 5.0f
#define AGV_RUD_WHEEL_RATIO -0.4f                                                                                       
#define AGV_WHEEL_R 0.05f
#define AGV_CHASSIS_R 0.35335F
#define AGV_RUDDER_MOVE_D 0.01f
#define AGV_RUDDER_MOVE_SMOOTHD 0.0025f
#define AGV_RUDDER_MOVE_RECOVER 0.001f
#define AGV_RUDDER_MIN_ERR 0.5f
#define AGV_RUDDER_DEATHZOON_SPD 1000.0f
#define AGV_RUDDER_START_SPD 1000.0f
#define AGV_RUDDER_STOP_SPD 1000.0f
#define AGV_SPD_MOV_D 10.0f
#define AGV_SPD_MOV_SMOOTHD 10.0f
#define AGV_SPD_MIN_ERR 100000.0f
#define SIN_60 0.86602540378443864676372317075294F
#define AGV_LIFT_CALI_CUR -700.0f
#define AGV_LIFT_DIR 1.0f
#define AGV_LIFT_LOCK_CNT 0x1FF
#define AGV_LIFT_LOCK_SPD 10.0f
#define AGV_LIFT_ANG_RNG 90.0f
#define AGV_LIFT_RELEASE_CNT 0x8F
#define AGV_LIFT_SAFE_ANG 5.0f
#define AGV_LIFT_MOVE_D 0.05f
#define AGV_REST_CNT 0x1Ff
#define AGV_START_CNT 0x0f
#define AGV_STOP_CNT 0x0f
#define AGV_STOP_ACC 2.5f
#define AGV_NORMAL_SPD 1.5f
#define AGV_SLOW_SPD 0.08f
typedef struct
{
	uint8_t rudder_m_id;
	uint8_t wheel_m_id;
	CAN_Port rudder_m_port;
	CAN_Port wheel_m_port;
	uint8_t hall_ch;
	float offset_ang;
}wheelGroup_Init_Struct;
class wheel_group
{
public:
	
	PidParam rudder_inner_param[1] = {
		{0.001,0,0,0.01,(float)60000}
	};
	PidParam rudder_outer_param[1] = {
		{1,0,0,0.01,(float)100000}
	};
	PidParam wheel_inner_param[1] = {
		{0.001,0,0,0.01,(float)60000}
	};
	Pid rudder_inner;
	Pid rudder_outer;
	Pid wheel_inner;
	uint8_t start_cnt;//align
	uint8_t rudder_rest_flag;
	uint8_t rudder_sooth_flag;
	uint8_t align_start_flag = 0;//align
	uint8_t align_flag = 0;//align
	uint8_t shift_flag = 0;
	uint8_t last_hall = 0;//align
	uint8_t rest_flag = 1;
	uint16_t rest_cnt;
	uint16_t move_cnt;
	uint16_t stop_cnt;
	uint16_t set_zero_wait_cnt = 0;//align
	uint8_t set_zero_flag = 0;//align
	float target_vx;
	float target_vy;
	float vel;
	float ang;
	float r_vel;
	float r_ang;
	float d_ang;
	float d_r_ang;
	float ang_offset;
	float rest_ang;
	float rud_m_ang;
	float rud_m_spd;
	float whe_m_spd;
	
	uint8_t vel_enable;
	uint8_t rudder_ready;
	AK_Motor rud_m;
	AK_Motor whe_m;
	
	Advanced_PID wheel_inner_pid = Advanced_PID(&whe_m.status.speed);
	BasePidParam wheel_inner_pid_param = {0.5,0,0,0,(float)60000};
	float wheel_inner_Ff = 0;
	Advanced_PID rudder_inner_pid = Advanced_PID(&rud_m.status.speed);
	BasePidParam rudder_inner_pid_param = {0.5,0,0,0,(float)60000};
	float rudder_inner_Ff = 0;
	Advanced_PID rudder_outer_pid = Advanced_PID(&rud_m.status.position_overround);
	BasePidParam rudder_outer_pid_param = {10,0,0,0,(float)10000};
	float rudder_outer_Ff = 0;
	
	float wheel_spd_err;
	float rudder_spd_err;
	float rudder_ang_err;
	In_Item align_hall;
	wheelGroup_Init_Struct init;
	wheel_group(wheelGroup_Init_Struct _init) : 
	rud_m(_init.rudder_m_port, _init.rudder_m_id, 1),
	whe_m(_init.wheel_m_port, _init.wheel_m_id, 0),
	align_hall(_init.hall_ch, in_pull_up),
	ang_offset(_init.offset_ang),
	init(_init)
	{
		
		
		
	};
	void init_param();
	void start_align();
	void ctrl(float vx, float vy);
	void ctrl(float vx, float vy, float rud_spd, float whe_acc, uint8_t vel_enable_);
};

class agvLift 
{
public:
	AK_Motor motor;
	agvLift(CAN_Port canPort, uint8_t id) : motor(canPort, id, 0){}
	uint8_t align_if = 0;
	float target_ang;
	float now_persent;
	uint16_t lock_cnt;
	uint16_t release_cnt;
	uint16_t wait_cnt;
	void ctrl(float percent);

};
typedef struct
{
	float vx;
	float vy;
	float yaw;
	float yaw_gyro;
	uint8_t global;
}vision_cmd;
extern uint32_t agv_task_buf[AGV_TASK_SIZE];
void agv_task_callback(void const* argument);
typedef enum
{
	slow,
	normal,
	stop
}agv_run_mode;
class agvTask : public RTOS_Task
{
public:
	agv_run_mode mode;
	vision_cmd vision;
	float vel_ang, vel_norm;
	float real_vx, real_vy;
	float last_vx, last_vy, last_omega = 1;
	wheel_group wg_l, wg_r, wg_b;
	agvLift lf_l, lf_r, lf_b;
	float agv_vx, agv_vy, agv_omega;
	uint8_t recover_flag = 0;
	agvTask(wheelGroup_Init_Struct _wheel_init[3]):
	RTOS_Task(agv_task_callback, osPriorityNormal, AGV_TASK_SIZE, agv_task_buf),
	wg_l(_wheel_init[1]),
	wg_r(_wheel_init[2]),
	wg_b(_wheel_init[0]),
	lf_l(agvLift(CAN3,0X17)),
	lf_r(agvLift(CAN2,0X21)),
	lf_b(agvLift(CAN1,0X0D))
	{	
		wg_l.rest_ang = AGV_PI/6;
		wg_r.rest_ang = -AGV_PI/6;
		wg_b.rest_ang = AGV_PI/2;
	}
	void update();
};
extern agvTask agv;
#endif
