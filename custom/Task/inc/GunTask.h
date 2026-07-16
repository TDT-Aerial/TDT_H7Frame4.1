#ifndef _GUNTASK_H
#define _GUNTASK_H

#include "board.h"
#include "PWM_Items.h"
#include "PID_Controller.h"
#include "AdvancedPID_Controller.h"
#include "CAN_Motor.h"
#include "RTOS_Task.h"
#include "OLED.h"
#include "sbus.h"
#include "UAV_Gimbal_Task.h"
#include "StaticPathPlan.h"
#include "pid.h"


#define FM_LOCK_MIN_SPD 100
#define FM_LOCK_MAX_CUR 9000
#define FM_LOCK_JUDG_TIM 500
#define FM_UNLOCK_JUDG_TIM 500
#define ONE_BULLET_POSITION 2592
#define FM_MIN_ERR 10
//#define ONE_BULLET_POSITION 1992.4364f
//#define ONE_BULLET_POSITION 2565
#define LOCK_JUDG_POSITION_DIFFER ONE_BULLET_POSITION*10
#define LOCK_DISSMISS_TIME 100
#define RUN_CIRCLE_TIME 2
#define SAME_POSITION_ACCEPTABLE_DIFF 360
#define FULL_FREQ 23
#define SLOW_FREQ_1 17.5
#define SLOW_FREQ_2 8.5
#define ROTOR_READY_TIM 2
#define ROTOR_OFF_TIM 4
#define ROTOR_SPD 37
#define MIN_ROTOR_SPD 20
#define MAX_ROTOR_SPD 40
#define MIN_ACCEPTABLE_BLT_SPD 10
#define ROTOR_DIFFER 0
#define FIRE this->fm_freq = FULL_FREQ
#define BASE_FIRE this->fm_freq = SLOW_FREQ_1
#define CHECK_FIRE this->fm_freq = SLOW_FREQ_2
#define CEASE_FIRE this->fm_freq = 0
#define MIN_BLT_SPD 22
#define MAX_BLT_SPD 24
#define NORMAL_BLT_SPD 23
#define NORMAL_VOL 24.0f
#define BASE_SHOOT_TIM 1
#define BASE_RST_TIM 0.6
typedef enum
{
	unlock,
	lock
}lock_flag;

typedef enum
{
	off,
	on
}rotor_state;


typedef enum
{
	N = -1,
	P = 1
}direction;
class gun : public RTOS_Task
{
public:
	uint8_t debug_flag = 0;
	uint8_t one_bullet_flag;
	float motor_spd = ROTOR_SPD;
	float motor_differ = ROTOR_DIFFER;
	float fm_freq = 0;
	float bullet_spd;
	float bullet_ctrl_kp = 1;
	SPP rotor_spd_spp_r = SPP({0,0}, {ROTOR_SPD - ROTOR_DIFFER}, ROTOR_READY_TIM);
	SPP rotor_spd_spp_l = SPP({0,0}, {ROTOR_SPD + ROTOR_DIFFER}, ROTOR_READY_TIM);
	SPP rotor_stop_spp_r = SPP({ROTOR_SPD - ROTOR_DIFFER}, {0,0}, ROTOR_OFF_TIM);
	SPP rotor_stop_spp_l = SPP({ROTOR_SPD + ROTOR_DIFFER}, {0,0}, ROTOR_OFF_TIM);
	float vol_fac;
	
	
	
gun();
	
	DJI_Motor fm_motor = DJI_Motor(CAN1, 0X201, DJI_M2006);//feed mechanism motor
	PID_Ctrl fm_spd = PID_Ctrl(2,0,0,0.001f,DJI_Motor::getCurrentLimit(DJI_M2006),&fm_motor.canInfo.speed_dps);
	//PID_Ctrl fm_pos = PID_Ctrl(5,0,0,0,DJI_Motor::getSpeedLimit(DJI_M2006),&fm_motor.canInfo.total_angle_f);
	Advanced_PID fm_pos = Advanced_PID(&fm_motor.canInfo.total_angle_f);
	BasePidParam pos_pid = {40,5000,0.02,0.1f,(float)DJI_Motor::getSpeedLimit(DJI_M2006)*6};
	float pm_Ff = 0;



	brushless_motor left_motor ;
	brushless_motor right_motor;
	
	Graphics_Page gun_state_monitor;
	FloatLable spd_lable = FloatLable({0,16}, "spd:", &this->motor_spd, 4,1);
	FloatLable differ_lable = FloatLable({0,32}, "differ:", &this->motor_differ, 4,1);
	FloatLable freq_lable = FloatLable({0,48}, "freq:", &this->fm_freq, 4,1);
	void gun_update();
	void fm_update();
	
	int16_t lock_time = 0;
	direction main_dir = P;
	direction m_direction = P;
	uint32_t circle_time = 1;
	lock_flag LockFlag = unlock;
	rotor_state RotorState;
	float current_position;
	
	float rotor_on_tim = 0;
	float rotor_off_tim = 0;
	float unitD_pos;
	void fm_lock_check();
	void fm_lock_handle();
	void excutePos();

};

#endif
