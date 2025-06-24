#ifndef _DART_TASK_H
#define _DART_TASK_H

#include "board.h"
#include "CAN_Motor.h"
#include "AdvancedPID_Controller.h"
#include "RTOS_Task.h"
#include "sbus.h"
#include "StaticPathPlan.h"
#include "PWM_Items.h"

#define LOCK_MIN_SPD 100
#define LOCK_MAX_CUR 6000
#define LOCK_JUDG_TIM 50
#define MAX_ANG_ERR 1000

#define TRIGGER_ANG 50
#define MID_ANG 90

#define CUR_MOD 0
#define SPD_MOD 1
#define POS_MOD 2
#define CALI_MODE SPD_MOD

#if CALI_MODE == CUR_MOD
#define CALI_CUR -4500
#endif
#if CALI_MODE == SPD_MOD
#define CALI_SPD -4000
#endif
#if CALI_MODE == POS_MOD
#define CALI_D_POS -0.001F
#endif

#define PM_DIR -1



#define UP_POS 42000
//#define UP_POS 10000
#define REST_POS UP_POS - 1000
#define COCKED_POS 7000
#define DOWN_POS 500

class pull_machine
{
public:
	typedef enum
	{
		rest,
		trigger
	}trigger_mode;
	trigger_mode pm_trgMod = rest;

	typedef enum
	{
		pos_mod,
		spd_mod,
		cur_mod
	}dart_ctrl_mod;
	dart_ctrl_mod ctrlMod = pos_mod;

	typedef enum
	{
		wait_lock,
		go_up
	}cali_state;
	cali_state pm_caliSta = wait_lock;
	
	typedef enum
	{
		pull_machine_ok,
		no_motor_online,
		motor_lock
	}err_code;
	err_code err = pull_machine_ok;

	uint8_t lock_flag = 0;
	uint16_t lock_tim = 0;

	float dest_pos;
	float dest_spd;
	float spd;
	float pos;
	float real_cur;
	float set_cur;
	float pos_offset[4] = {0,0,0,0};
	// DJI_Motor pm_m1 = DJI_Motor(CAN1, 0X201, DJI_M3508);
	// DJI_Motor pm_m2 = DJI_Motor(CAN1, 0X202, DJI_M3508);
	// DJI_Motor pm_m3 = DJI_Motor(CAN1, 0X203, DJI_M3508);
	// DJI_Motor pm_m4 = DJI_Motor(CAN1, 0X204, DJI_M3508);
	servo trigger_servo = servo(3);
	DJI_Motor pm_m1;
	DJI_Motor pm_m2;
	DJI_Motor pm_m3;
	DJI_Motor pm_m4;
	DJI_Motor *Motor_List[4] = {NULL,NULL,NULL,NULL};
	uint8_t observer_motor_index = 3;
	uint8_t cali_ok = 0;

	Advanced_PID spd_pid;
	Advanced_PID ang_pid;
	
	
	float start_plan_tim;
	float now_target_pos;
	SPP pm_path_plan;
	float pos_Ff = 0;
	uint8_t move(float target_pos, float tim_len);
	
	
//	BasePidParam spd_pid_param = {5, 5, 0, 1, (float)DJI_Motor::getCurrentLimit(DJI_M3508)};
	BasePidParam spd_pid_param[2] = {
									{5, 50000, 0.025f, 0.02f, (float)DJI_Motor::getCurrentLimit(DJI_M3508)},
									{5, 50000, 0.025f, 0.02f, (float)DJI_Motor::getCurrentLimit(DJI_M3508)}
									};
	BasePidParam ang_pid_param[2] = {{20, 500, 0.00f, 0.07f, (float)DJI_Motor::getSpeedLimit(DJI_M3508)*10},
									{100, 60000, 0.00f, 0.04f, (float)DJI_Motor::getSpeedLimit(DJI_M3508)*10}
									};

	#define OBSERVER_MOTOR this->Motor_List[this->observer_motor_index]
	#define POS_ERR this->dest_pos - this->pos
	pull_machine() : pm_m1(DJI_Motor(CAN1, 0X201, DJI_M3508)),
					 pm_m2(DJI_Motor(CAN1, 0X202, DJI_M3508)),
					 pm_m3(DJI_Motor(CAN1, 0X203, DJI_M3508)),
					 pm_m4(DJI_Motor(CAN1, 0X204, DJI_M3508)),
					 spd_pid(Advanced_PID(&this->spd)),
					 ang_pid(Advanced_PID(&this->pos))				 
	{

		spd_pid.setBasePidArray(this->spd_pid_param, 2);
		ang_pid.setBasePidArray(this->ang_pid_param, 2);
		
		ang_pid.setFfValueArray(&this->pos_Ff, 1);
		
		spd_pid.setParamIndex(0,0,0,0);
		ang_pid.setParamIndex(0,0,0,0);


		uint8_t i = 0;
		Motor_List[i++] = &this->pm_m1;
		Motor_List[i++] = &this->pm_m2;
		Motor_List[i++] = &this->pm_m3;
		Motor_List[i++] = &this->pm_m4;
	}


	void lock_check();
	void set_zero();
	void index_switch();
	void observer();

	uint8_t setPos(float dest_pos_);
	void setSpd(float dest_spd_);
	void setCur(float dest_cur_);

	void ctrlPos();
	void ctrlSpd();
	void ctrlCur();
	
	void trigger_trigger()
	{
		this->pm_trgMod = trigger;
	}
	
	void trigger_rest()
	{
		this->pm_trgMod = rest;
	}
	void cali();
	void update();
	

};


class Dart_Task : public RTOS_Task
{
public:
	typedef enum
	{
		rest,				//空闲待命
		bolt_rearward,		//枪机后移
		feeding,			//进弹
		cocked,				//待发
		trigger_trigger,	//击发
		reposition			//复位
		
	}dart_state;

	uint8_t tmp_state = 0;
	dart_state dt_sta = reposition;	//在校准之后需要复位
	uint8_t sta_completed_flag = 0;	//当前状态完成标志位,可以自定义
public:
Dart_Task();
	pull_machine pm = pull_machine();

	float start_tim = 0;
	float wait_tim = 0;
	uint8_t waiting(float tim);
	float circle_tim;
	float circle_start_tim;
	void state_change();
	void state_machine();
	void update();
};
#endif
