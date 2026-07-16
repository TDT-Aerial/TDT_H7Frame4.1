#ifndef _UAV_GIMBAL_TASK_H
#define _UAV_GIMBAL_TASK_H

#define GIMBAL_NEW 1

#include "board.h"
#include "RTOS_Task.h"
#include "CAN_Motor.h"
#include "AdvancedPID_Controller.h"
#include "Board_IMU_Task.h"
#include "math.h"
#include "StaticPathPlan.h"
#include "DynamicPathPlan.h"
#include "vision_task.h"
#include "Differ_Calc.h"
#include "CAN_Msg.h"
#include "Quat.h"
#include "filter.h"
#include "pid.h"
#include "led_task.h"
#include "files_manager.h"
#include "Matrix.h"

#define UAV_GIMBAL_MOUSE_SENS 0.002f
#define UAV_GIMBAL_MOUSE_OFFSET_SENS 0.00005f
#define UAV_GIMBAL_BASE_HIT_MOUSE_SENS 0.5f*UAV_GIMBAL_MOUSE_SENS
#define UAV_GIMBAL_REMOTER_SENS 0.001f;
#define UAV_GIMBAL_REMOTOR_OFFSET_SENS 0.000005f
#define UAV_GIMBAL_BASE_HIT_PIT_OFFSET_UNIT 0.15f
#define UAV_GIMBAL_BASE_HIT_YAW_OFFSET_UNIT 0.15f
#define UAV_GIMBAL_BASE_HIT_REMOTER_SENS 0.5f*UAV_GIMBAL_REMOTER_SENS
#define UAV_PITCH_MAX_OFFSET 8
#define UAV_YAW_MAX_OFFSET 1
#define YAW_MOTOR_MID 130
#define YAW_MOTOR_LIMIT_H YAW_MOTOR_MID + 60
#define YAW_MOTOR_LIMIT_L YAW_MOTOR_MID - 130
//#define PIT_MOTOR_LIMIT_H -40
//#define PIT_MOTOR_LIMIT_L 0
#if GIMBAL_NEW
#define PIT_MOTOR_LIMIT_H 50
#define PIT_MOTOR_LIMIT_L -8
#else
#define PIT_MOTOR_LIMIT_H 84
#define PIT_MOTOR_LIMIT_L 17
#endif
#define PIT_MOTOR_ANG_GAIN 1
#define YAW_SPD_LIM 50
#define PIT_SPD_LIM 50
#define YAW_ACC_LIM 100
#define PIT_ACC_LIM 100
#define USE_ACC_FILTER 0
#define VIS_FOLLOW_ERR 0.5
#define UAV_GIMBAL_USE_CLASSIC_PID 1
#define COM_SEND_FREQ_DIV 10
#define USE_GIM_FILE_IF 0
#define SET_YAW_OFFSET -0.025f
#define SET_PIT_OFFSET 0.023f
#define UAV_GIMBAL_CRUISE_YAW_SPD 60.0f
#define UAV_GIMBAL_CRUISE_PIT_SPD 140.0f
#define UAV_GIMBAL_CRUISE_YAW_MARGIM 30.0f
#define UAV_GIMBAL_CRUISE_PIT_MARGIM 5.0f


void UAV_Gimbal_Task_Entry(void const* argumrnt);
extern uint32_t UAV_Gimbal_Task_Buff[UAV_GIMBAL_TASK_SIZE];





typedef enum
{
	catching,
	following
}vision_catch_state;

typedef enum
{
	gim_deforce,
	init_cali,
	remoter_ctrl,
	vision_ctrl,
	vision_debug,
	cruise,
	return_zero
}gimbal_state;

#pragma pack(1)
typedef union 
{
	uint8_t data[8];
	struct{
		uint16_t bulletSpeed;           //��ǰ����	
		uint8_t bulletFreq;
		uint8_t mycolor:1;				//��1��0
		uint8_t cas_sta:1;
		uint8_t outPostSpin:1;	
		uint8_t Cruise_Bolck : 1;	
		//remain:4
	}JudgeAbout1;
}JudgeAbout1;//0x401
#pragma pack()

class Judg_Msg1 : public CAN_RxMsg
{
public:
	Judg_Msg1() : CAN_RxMsg(CAN1, 0x401){}
	JudgeAbout1 judg_dat1;
    float bullet_spd;
	void calc(uint8_t* data) override 
	{
		memcpy(judg_dat1.data, data, 8);
        bullet_spd = (float)judg_dat1.JudgeAbout1.bulletSpeed/100;
        board_vision.vis_send_dat.vision_send_struct.bulletSpeed = (bullet_spd > 10)?bullet_spd:20;
		//board_vision.vis_send_dat.vision_send_struct.enemyColor = (judg_dat1.JudgeAbout1.mycolor==0)?2:0;
		board_vision.vis_send_dat.vision_send_struct.enemyColor = 0;
	}
};

#pragma pack(1)
typedef union
{
	uint8_t data[8];//32+16+5+8
	struct{
//		/*UI绘制相关数据*/
		uint8_t fireDecision : 3;
		uint8_t UI_Flash : 1;
		uint8_t ENEMY_ID : 4;
		uint8_t vision_state : 1;
		uint8_t building_mod : 1;
		uint8_t spin_mod : 1;
		//uint16_t online_state : 9;
		uint8_t rotor_state : 2;
		uint8_t sniper_mod :1;
		float distance;
		
	};//remain:?bit
}DisplayAbout5;//0x104
typedef union
{
	uint8_t data[8];//32+16+5+8
	struct{
//		/*UI绘制相关数据*/
		float vis_yaw;
		float vis_pit;
		
	};//remain:?bit
}DisplayAbout6;//0x105
typedef union
{
	uint8_t data[8];//32+16+5+8
	struct{
//		/*UI绘制相关数据*/
		uint8_t NUC_Online : 1;
		uint8_t CAS_State : 1;
		uint8_t PS_Lock : 1;
		
		
	};//remain:?bit
}StateAbout;//0x106

typedef union
{
	uint8_t data[12];
	struct
	{
		float yaw_offset;
		float pitch_offset;
		float rotor_spd;
	}gim_str;
}gim_file;
#pragma pack()

class overRoundAng
{
public:
	overRoundAng(){};
	float ang;
	float ang_overround;
	int16_t round;
	float apply(float ang_)
	{
		if (ang - ang_ > 180)
		{
			round++;
		}
		else if (ang - ang_ < -180)
		{
			round--;
		}
		ang = ang_;
		ang_overround = ang + round * 360;
		return ang_overround;
	}
		
};


class UAV_Gimbal : public RTOS_Task
{

public:
	DisplayAbout5 display5;
	DisplayAbout6 display6;
	StateAbout state_about;


	
	Euler_Ang imu_WSU;
	Euler_Ang imu_rate_WSU;
	Euler_Ang ENU_euler;
	Euler_Ang roll_compansate_enu;
	Euler_Ang imu_mid;
	Euler_Ang roll_compansate_mid;
	Gimbal_Attitude local_ENU;
	Gimbal_Attitude vision_send_EDN;	//WSU?
	Gimbal_Attitude vision_recv_ENU;
	Gimbal_Attitude local_rate_ENU;
	Gimbal_Attitude local_target_ENU;
	Gimbal_Attitude roll_compensate_ENU;
	Gimbal_Attitude roll_compensate_ENU_target;
	Gimbal_Attitude roll_compensate_ENU_local_target;
	Quaternion gun_point_vec;
	Quaternion gravity_vec;
	Quaternion gimbal_quat_enu;
	Quaternion b_acc;
	Quaternion w_acc_dir;
	vec3D w_acc;
	vec3D w_spd;
	vec3D w_pos;
	vec3D gravity;
<<<<<<< Updated upstream
	
	vision_catch_state vis_catch_sta;
	uint8_t spd_limit_index = 0;
	float acceptable_vis_err = 0;
#if USE_ACC_FILTER
	accLimitedFilter yaw_target_f = accLimitedFilter(YAW_SPD_LIM, YAW_ACC_LIM);
    accLimitedFilter pit_target_f = accLimitedFilter(PIT_SPD_LIM, PIT_ACC_LIM);
#else
	float yaw_spd_limit[2] = {50, 300};
	float pit_spd_limit[2] = {50, 300};
    spdLimitedFilter yaw_target_f = spdLimitedFilter(yaw_spd_limit[0]);
    spdLimitedFilter pit_target_f = spdLimitedFilter(pit_spd_limit[0]);
#endif
=======
	float local_g_mod = 0;
	
	uint8_t spd_lim_index = 1;
	vis_aim_sta aim_sta = catching;
	float vis_max_err;
	uint8_t vis_err_acceptable_if = 0;
	float yaw_spd_lim[2] = {300, -1};
	float pit_spd_lim[2] = {50, 300};
    spdLimitedFilter yaw_target_f = spdLimitedFilter(yaw_spd_lim[1]);
    spdLimitedFilter pit_target_f = spdLimitedFilter(pit_spd_lim[1]);

>>>>>>> Stashed changes
	overRoundAng local_yaw_overround;
	overRoundAng vis_yaw_overround;	

    //DM_Motor pitch_m = DM_Motor(0x0b, 0x1b, CAN2);
	DM_Motor pitch_m = DM_Motor(0x0D, 0x1D, CAN2);
	
#if GIMBAL_NEW
	DJI_Motor yaw_m = DJI_Motor(CAN1, 0X208, DJI_GM6020);
#else
	DJI_Motor yaw_m = DJI_Motor(CAN1, 0X205, DJI_GM6020);
<<<<<<< Updated upstream
	//DJI_Motor roll_m = DJI_Motor(CAN1, 0X201, DJI_M2006);
=======
#endif
>>>>>>> Stashed changes

    Advanced_PID pit_pid;
    Advanced_PID pit_rate_pid;
    Advanced_PID yaw_pid;
    Advanced_PID yaw_rate_pid;
<<<<<<< Updated upstream
//	PidParam yaw_classic_base[2] = {
//		{20,500,0.8,0.01,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6},
//		{5,500,1.75,0.2,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6}
//	};
//	PidParam yaw_classic_base[2] = {
//		{20,500,0.5,0.05,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6},
//		{5,200,0.2,0.1,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6}//200.0.2
//	};
//	PidParam yaw_rate_classic_base[2] = {
//		{80,0,0,0,(float)DJI_Motor::getCurrentLimit(DJI_GM6020), 1},
//		{80,0,0,0,(float)DJI_Motor::getCurrentLimit(DJI_GM6020), 1}
//	};
//	PidParam pit_classic_base[2] = {
//		{15,500,0.5,0.05,300},
//        {10,500,0.8,0.1,300},
//	};
//	PidParam pit_rate_classic_base[2] = {
//		{0.005,0,0,0.01,(float)4},
//		{0.005,0,0,0.01,(float)4}
//	};
	PidParam yaw_classic_base[2] = {
		{20,400,0,0.05,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6},
		{20,400,0.7,0.05,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6}//200.0.2
=======
	#define GIMBAL_PID_PLAN_NUM 4
    #define GIMBAL_MANUAL_PID 0
    #define GIMBAL_VIS_PID 1
	#define GIMBAL_VIS_SOFT_PID 2
	#define GIMBAL_VIS_CATCH_PID 2
	#define GIMBAL_OUTPOST_CATCH_PID 3
	#define GIMBAL_OUTPOST_FOLLOW_PID 2
	
	
	#define OUTPOST_STATE_CHANGE_ERR 0.9f
	
	uint8_t outpost_hit_state;
	float last_outpost_yaw_err = 0;
	
	PidParam yaw_classic_base[GIMBAL_PID_PLAN_NUM] = {
		{20,200,0,0.3,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6},
		{10,400,0.4,0.1,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6},//200.0.2
		{20,1000,0.8,0.03,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6},
		{100,400,3,0.1,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6}//200.0.2
		//200.0.2
>>>>>>> Stashed changes
	};
#if GIMBAL_NEW
	PidParam yaw_rate_classic_base[GIMBAL_PID_PLAN_NUM] = {
		{80,0,0,0,(float)DJI_Motor::getCurrentLimit(DJI_GM6020), 1},
		{70,0,0,0,(float)DJI_Motor::getCurrentLimit(DJI_GM6020), 1},
		{50,0,0,0,(float)DJI_Motor::getCurrentLimit(DJI_GM6020), 1},
		{10,0,0,0,(float)DJI_Motor::getCurrentLimit(DJI_GM6020), 1}
	};
#else
	PidParam yaw_rate_classic_base[2] = {
		{40,0,0,0,(float)DJI_Motor::getCurrentLimit(DJI_GM6020), 1},
		{40,0,0,0,(float)DJI_Motor::getCurrentLimit(DJI_GM6020), 1}
	};
#endif
	PidParam pit_classic_base[GIMBAL_PID_PLAN_NUM] = {
		{40,500,0.5,0.1,300},
        {40,500,0.5,0.2,300},
		{40,500,0.5,0.2,300},
		{40,500,0.5,0.2,300}
	};
	PidParam pit_rate_classic_base[GIMBAL_PID_PLAN_NUM] = {
		{0.005,0,0,0.01,(float)4},
		{0.005,0,0,0.01,(float)1.5},
		{0.005,0,0,0.01,(float)1.5},
		{0.005,0,0,0.01,(float)1.5},
	};
	
	Pid yaw_classic_pid;
	Pid yaw_rate_classic_pid;
	Pid pit_classic_pid;
	Pid pit_rate_classic_pid;
    
	uint8_t now_plan_num;
	uint8_t CAS_Sta = 0;	//CAS if
	uint8_t Cruise_Block_Flag = 0;
	uint8_t reboot_flag = 0;

	BasePidParam pit_base[GIMBAL_PID_PLAN_NUM] = {
        {15,0,0.1,0.01,300},
        {5,300,0.15,0.1,300},
		{20,500,0,0.1,300}
    };
    BasePidParam pit_rate_base[GIMBAL_PID_PLAN_NUM] = {
        {0.015,0,0,0,(float)4},
        {0.015,0,0,0,(float)4},
		{0.015,0,0,0,(float)4}
    };
    BasePidParam yaw_base[GIMBAL_PID_PLAN_NUM] = {
        {15,500,0.8,0.05,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6},
        {2,500,0.5,0.1,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6},
		{3.5,100,0.05,0.1,(float)DJI_Motor::getSpeedLimit(DJI_GM6020) * 6}
    };
    BasePidParam yaw_rate_base[GIMBAL_PID_PLAN_NUM] = {
        {40,0,0,0,(float)DJI_Motor::getCurrentLimit(DJI_GM6020)},
        {40,0,0,0,(float)DJI_Motor::getCurrentLimit(DJI_GM6020)},
		{100,0,0,0,(float)DJI_Motor::getCurrentLimit(DJI_GM6020)}
    };
	
	music_note lock_voice[7];
	music_note build_voice[3];
	music_note unbuild_voice[3];
	Lpf2p base_yaw_vis_filter;
	Lpf2p base_pit_vis_filter;

    AdvancedDifferParam yaw_diff[GIMBAL_PID_PLAN_NUM] = {
        {0,0.5,1},
        {0,0.5,0.1},
		{0,0.001,0.1},
		{0,0.001,0.1}
    };
     AdvancedDifferParam pit_diff[GIMBAL_PID_PLAN_NUM] = {
        {1,0.5,1},
        {1,0.5,1},
		{1,0.5,1},
		{1,0.5,1}
    };
	 
	differ yaw_differ = differ(0.01, 100);
	differ pitch_differ = differ(0.01, 100);
	differ yaw_differ2 = differ(0.01, 100);
	differ pitch_differ2 = differ(0.01, 100);

	uint8_t rt0_state = 0;
	MotionState yaw_tar;
	MotionState pit_tar;
	DynPath yaw_path_plan = DynPath(&yaw_tar);
	DynPath pit_path_plan = DynPath(&pit_tar);
	
	
	
	float pit_rate_ff = 0;
    float pit_ff = 0;
    float yaw_rate_ff = 0;
    float yaw_ff = 0;
<<<<<<< Updated upstream
	
	float yaw_ff_k[GIMBAL_PID_PLAN_NUM] = {1,2,0.5};
	float yaw_rate_ff_k[GIMBAL_PID_PLAN_NUM] = {20,20,0};
	float pit_ff_k[GIMBAL_PID_PLAN_NUM] = {1, 1, 0};
	float pit_rate_ff_k[GIMBAL_PID_PLAN_NUM] = {0.001f,0.0001f,0};
=======
	float yaw_ff_k[GIMBAL_PID_PLAN_NUM] = {1,2,2,2};
	float yaw_rate_ff_k = -20;
	float pit_ff_k = 1;
	float pit_rate_ff_k = 0.15f;
>>>>>>> Stashed changes
	float pit_phy_zero = -14.4967709;
	
/*
x=-0.1959705688075
y=0.9630159491024
z=-0.1849211127362
*/
	float yaw_compensating;
	float pitch_compensating;
	float yaw_compensating_fac = -550;
	float pitch_compensating_fac = -0.035f;
	float pit_zero_motor_ang = 70;
	float outpost_pitch_offset = 0;
	float ground_pitch_offset = 0;
	const vec3D r = {-0.1959705688075f, 0.9630159491024f, -0.1849211127362f};
	
	
	float yaw_margin_p = 0;
	float yaw_margin_n = 0;
	float pit_margin_p = 0;
	float pit_margin_n = 0;
	
	float yaw_limit_h;
	float yaw_limit_l;
	float pit_limit_h;
	float pit_limit_l;
	
	float zero_yaw;
	
	float base_hit_pit = 0;
	float base_hit_pit_offset = 0;
	float base_hit_yaw_offset = 0;
	float yaw_cruise_spd = UAV_GIMBAL_CRUISE_YAW_SPD;
	float pit_cruise_spd = UAV_GIMBAL_CRUISE_PIT_SPD;
	float last_run_time;
	
	float d_euler_[3][1];
	
	Matrix<3,1> target_d_euler;
	Matrix<3,1> target_body_angle_speed;
	Matrix<3,1> body_angle_speed;
	Matrix<3,1> d_euler;
	Matrix<3,1> real_body_angle_speed;
	Matrix<3,1> real_d_euler;
	Matrix<3,3> W;
	
	float pm_torque;
	float ym_torque;
	
	uint8_t ComSendCnt = 0;
	uint8_t ComSendRingId = 0;
	Judg_Msg1 judg_data_1;
	uint8_t check_flag = 0;

	gim_file gim_file_str;
#if USE_GIM_FILE_IF
	file gim_file = file("0:gim");
#endif
public:
	gimbal_state gim_sta = init_cali;
	gimbal_state gim_sta_before_deforce = init_cali;
	


	UAV_Gimbal();
	uint8_t all_motor_online();
	void observer();
	void yaw_ctrl();
	void pitch_ctrl();
	void roll_ctrl();
	void gimbal_ctrl();
	void state_machine();
	void state_change();
	void update();
	void keyboardMouse_ctrl();

	void limit_check();
	void remoter_control();
	void vision_control();
	void cruise_ctrl();
	void return_zero_ctrl();
	void deforce_handler();
	void PID_Select();
	void ComSend();
	
	float yaw_align(const float base_yaw, float yaw);

};

#ifdef GIMBAL_TASK_IF
extern UAV_Gimbal gimbal;
#endif

#endif
