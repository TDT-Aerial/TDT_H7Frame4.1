#include "UAV_Gimbal_Task.h"
#include "frame_can.h"
#include "GunTask.h"
#include "math.h"

#ifdef GIMBAL_TASK_IF
UAV_Gimbal gimbal;
#endif
uint32_t UAV_Gimbal_Task_Buff[UAV_GIMBAL_TASK_SIZE];
//extern gun uav_gun;
//CAN_RxMsg* msg_ptr[10];
DJI_Motor test_mo = DJI_Motor(CAN1, 0X203, DJI_M2006);
float test_cur = 0;
void UAV_Gimbal_Task_Entry(void const* argumrnt)
{
//	for (uint8_t i = 0; i < 10; i++)
//	{
//		msg_ptr[i] = new CAN_RxMsg(CAN1, 0X203);
//	}
//	osDelay(100);
//	gimbal.gim_file.read(gimbal.gim_file_str.data, sizeof(gimbal.gim_file_str));
//	while (gimbal.gim_file.file_busy())
//	{
//		osDelay(1);
//	}
	LIMIT_MIN_MAX(gimbal.gim_file_str.gim_str.pitch_offset, -UAV_PITCH_MAX_OFFSET, UAV_PITCH_MAX_OFFSET);  
	LIMIT_MIN_MAX(gimbal.gim_file_str.gim_str.yaw_offset, -UAV_YAW_MAX_OFFSET, UAV_YAW_MAX_OFFSET);  
//	board_vision.vis_send_dat.vision_send_struct.yaw_offset = gimbal.gim_file_str.gim_str.yaw_offset;
//	board_vision.vis_send_dat.vision_send_struct.pitch_offset = gimbal.gim_file_str.gim_str.pitch_offset;
	while (!gimbal.all_motor_online())
	{	
		
		osDelay(1);
	}
	osDelay(3000);
	
    while (1)
    {
#ifdef GIMBAL_TASK_IF
        gimbal.update();
		//test_mo.setCurrent(test_cur);
#endif
        osDelay(2);
    }
    
}

//DJI_Motor *buff;
UAV_Gimbal::UAV_Gimbal() : RTOS_Task(UAV_Gimbal_Task_Entry, osPriorityNormal, UAV_GIMBAL_TASK_SIZE, UAV_Gimbal_Task_Buff),
yaw_pid(Advanced_PID(&local_ENU.y)),
yaw_rate_pid(Advanced_PID(&local_rate_ENU.y)),
pit_pid(Advanced_PID(&local_ENU.p)),
pit_rate_pid(Advanced_PID(&local_rate_ENU.p)) 
{
	//buff = new DJI_Motor(CAN1, 0X201, DJI_GM6020);
	
    yaw_pid.setBasePidArray(yaw_base, GIMBAL_PID_PLAN_NUM);
    yaw_pid.setAdDifferArray(yaw_diff, GIMBAL_PID_PLAN_NUM);
    yaw_pid.setFfValueArray(&this->yaw_ff, 1);

    pit_pid.setBasePidArray(pit_base, GIMBAL_PID_PLAN_NUM);
    //pit_pid.setAdDifferArray(pit_diff, GIMBAL_PID_PLAN_NUM);
	//pit_pid.setFfValueArray(&this->pit_ff, 1);

    yaw_rate_pid.setBasePidArray(yaw_rate_base, GIMBAL_PID_PLAN_NUM);
    pit_rate_pid.setBasePidArray(pit_rate_base, GIMBAL_PID_PLAN_NUM);
    yaw_rate_pid.setFfValueArray(&this->yaw_rate_ff, 1);
    pit_rate_pid.setFfValueArray(&this->pit_rate_ff, 1);

    yaw_pid.setParamIndex(0,0,0,0);
    pit_pid.setParamIndex(0,0,0,0);
    yaw_rate_pid.setParamIndex(0,0,0,0);
    pit_rate_pid.setParamIndex(0,0,0,0);
	pit_rate_pid.reversed_output = 1;
	
   
	
	yaw_classic_base[GIMBAL_OUTPOST_FOLLOW_PID].integralMethod = 1;
	yaw_classic_base[GIMBAL_OUTPOST_FOLLOW_PID].integralThreshold = 1.5;
//	yaw_classic_base[2].differentialMethod = 1;
	yaw_rate_pid.reversed_output = 1;
	yaw_classic_base[1].differentialMethod = 1;
	yaw_classic_base[2].differentialMethod = 1;
	yaw_classic_base[3].differentialMethod = 1;
	yaw_classic_pid.setPlanNum(GIMBAL_PID_PLAN_NUM);
	yaw_classic_pid.paramPtr = yaw_classic_base;
	for (uint8_t i = 0; i < GIMBAL_PID_PLAN_NUM; i++)
	{
		yaw_classic_pid.fbValuePtr[i] = &local_ENU.y;
	}
	yaw_classic_pid.FfValuePtr = &yaw_ff;


	yaw_rate_classic_pid.setPlanNum(GIMBAL_PID_PLAN_NUM);
	yaw_rate_classic_pid.paramPtr = yaw_rate_classic_base;
	for (uint8_t i = 0; i < GIMBAL_PID_PLAN_NUM; i++)
	{
		yaw_rate_classic_pid.fbValuePtr[i] = &local_rate_ENU.y;
	}
	yaw_rate_classic_pid.FfValuePtr = &yaw_rate_ff;
	
	
	pit_classic_base[1].differentialMethod = 1;
	pit_classic_base[2].differentialMethod = 1;
	pit_classic_pid.setPlanNum(GIMBAL_PID_PLAN_NUM);
	pit_classic_pid.paramPtr = pit_classic_base;
	for (uint8_t i = 0; i < GIMBAL_PID_PLAN_NUM; i++)
	{
		pit_classic_pid.fbValuePtr[i] = &local_ENU.p;
	}
	
	pit_classic_pid.FfValuePtr = &pit_ff;

	pit_rate_classic_pid.setPlanNum(GIMBAL_PID_PLAN_NUM);
	pit_rate_classic_pid.paramPtr = pit_rate_classic_base;
	for (uint8_t i = 0; i < GIMBAL_PID_PLAN_NUM; i++)
	{
		pit_rate_classic_pid.fbValuePtr[i] = &local_rate_ENU.p;
	}
	pit_rate_classic_pid.FfValuePtr = &pit_rate_ff;

#if UAV_GIMBAL_USE_CLASSIC_PID
	yaw_m.setAngleController(&yaw_classic_pid);
	yaw_m.setSpeedController(&yaw_rate_classic_pid);

	pitch_m.setAngleController(&pit_classic_pid);
	pitch_m.setSpeedController(&pit_rate_classic_pid);
#else
	pitch_m.setAngleController(&pit_pid);
    pitch_m.setSpeedController(&pit_rate_pid);

    yaw_m.setAngleController(&yaw_pid);
    yaw_m.setSpeedController(&yaw_rate_pid);
#endif

	base_yaw_vis_filter.SetCutoffFreq(500, 5);
	base_pit_vis_filter.SetCutoffFreq(500, 5);
	uint8_t i = 0;
	lock_voice[i] =  {CROTCHET_LENGTH, 5, 0};
	i++;
	lock_voice[i] =  {CROTCHET_LENGTH, 1, 1};
	i++;
	lock_voice[i] =  {CROTCHET_LENGTH, 7, 0};
	i++;
	lock_voice[i] =  {CROTCHET_LENGTH, 6, 0};
	i++;
	lock_voice[i] =  {CROTCHET_LENGTH, 5, 0};
	i++;
	lock_voice[i] =  {CROTCHET_LENGTH, 5, 0};
	i++;
	lock_voice[i] =  {HALF_NOTE_LENGTH, 3, 0};
	i++;
	
	i=0;
	build_voice[i] = {CROTCHET_LENGTH, 1, 0};
	i++;
	build_voice[i] = {CROTCHET_LENGTH, 2, 0};
	i++;
	build_voice[i] = {CROTCHET_LENGTH, 1, 0};
	i++;
	
	i=0;
	unbuild_voice[i] = {CROTCHET_LENGTH, 2, 0};
	i++;
	unbuild_voice[i] = {CROTCHET_LENGTH, 1, 0};
	i++;
	unbuild_voice[i] = {CROTCHET_LENGTH, 2, 0};
	i++;
	
	
	this->gim_file_str.gim_str.pitch_offset = SET_PIT_OFFSET;
	this->gim_file_str.gim_str.yaw_offset = SET_YAW_OFFSET;
	
	
	

}

float UAV_Gimbal::yaw_align(const float base_yaw, float yaw)
{
	if (fabsf(yaw - base_yaw) < 180)
	{
		return yaw;
	}
	else
	{
		if (yaw - base_yaw > 0)
		{
			return this->yaw_align(base_yaw, yaw - 360);
		}
		else
		{
			return this->yaw_align(base_yaw, yaw + 360);
		}
	}
	
}

uint8_t UAV_Gimbal::all_motor_online()
{
	return pitch_m.onlineFlag & yaw_m.onlineFlag;
}


float yaw_calc_err;
void UAV_Gimbal::observer()
{
	static uint8_t local_g_sample_flag = 1;
	static uint8_t local_g_sample_num = 0;
	static float* local_g_array;
	
	
	this->last_run_time = sysTimer_getTimeS();
	//Coordinate System Transformation
//    imu_WSU.x = board_imu.attitude_data.imuAngle[INS_ROLL_ADDRESS_OFFSET] * PI/180;
//    imu_WSU.y = board_imu.attitude_data.imuAngle[INS_PITCH_ADDRESS_OFFSET]  * PI/180;
//    imu_WSU.z = board_imu.attitude_data.yaw_overRound  * PI/180;
	imu_WSU.x = board_imu.FusionAngle.roll * PI/180;
    imu_WSU.y = board_imu.FusionAngle.pitch  * PI/180;
    imu_WSU.z = board_imu.FusionAngle.yaw  * PI/180;

	imu_rate_WSU.x = board_imu.attitude_data.gyro[INS_ROLL_ADDRESS_OFFSET] * 180/PI;
	imu_rate_WSU.y = board_imu.attitude_data.gyro[INS_PITCH_ADDRESS_OFFSET] * 180/PI;
	imu_rate_WSU.z = board_imu.attitude_data.gyro[INS_YAW_ADDRESS_OFFSET] *  180/PI;
	
	
    
    ENU_euler = EulerCoorTrans(imu_WSU, {0,0,PI});
//	imu_mid = EulerCoorTrans(imu_WSU, {-PI/2,0,0});
//	roll_compansate_mid = EulerCoorTrans(imu_mid, {0,-imu_mid.y,0});
//	roll_compansate_enu = EulerCoorTrans(roll_compansate_mid, {-PI/2,0,PI/2});
	
	
	this->gimbal_quat_enu = Euler2Quat(ENU_euler);
	Quaternion ori_vec = Quaternion(0,0,1,0);
	float g = local_g_sample_flag?board_imu.attitude_data.acc_m:this->local_g_mod;
	Quaternion ori_g = Quaternion(0,0,0, -1);
	this->gun_point_vec = (this->gimbal_quat_enu)*ori_vec*(~this->gimbal_quat_enu);
	this->gravity_vec = (~this->gimbal_quat_enu)*ori_g*(this->gimbal_quat_enu);
	this->gravity.x = this->gravity_vec.getX()*g;
	this->gravity.y = this->gravity_vec.getY()*g;
	this->gravity.z = this->gravity_vec.getZ()*g;
	roll_compansate_enu.x = asinf(this->gun_point_vec.getZ()/this->gun_point_vec.norm());
	roll_compansate_enu.z = -atanf(this->gun_point_vec.getX()/ this->gun_point_vec.getY());
	if (this->gun_point_vec.getY()<0 && this->gun_point_vec.getX()<0)
	{
		roll_compansate_enu.z += PI;
	}
	if (this->gun_point_vec.getY()<0 && this->gun_point_vec.getX()>0)
	{
		roll_compansate_enu.z -= PI;
	}
	roll_compensate_ENU.p = roll_compansate_enu.x*180/PI;
	roll_compensate_ENU.y = roll_compansate_enu.z*180/PI;
	//this->roll_compensate_ENU.p
    this->local_ENU.p = ENU_euler.x*180/PI;
    this->local_ENU.r = ENU_euler.y*180/PI;
    //this->local_ENU.y = ENU_euler.z*180/PI + 360*board_imu.attitude_data.yaw_round;
	//this->local_ENU.y = local_yaw_overround.apply(ENU_euler.z*180/PI);
	this->local_ENU.y = this->yaw_align(board_imu.FusionAngle.yaw, ENU_euler.z*180/PI);
	//this->local_ENU.y = board_imu.attitude_data.yaw_overRound;
	yaw_calc_err = this->local_ENU.y - board_imu.attitude_data.yaw_overRound;

	Euler_Ang raw_vis;
	raw_vis.x = 0;
	raw_vis.y = board_vision.vis_recv_dat.vision_recv_struct.pitch * PI/180;
	raw_vis.z = board_vision.vis_recv_dat.vision_recv_struct.yaw * PI/180;
	raw_vis = EulerCoorTrans(raw_vis, {0,0,PI});
	this->vision_recv_ENU.p = raw_vis.y * 180/PI;
	//this->vision_recv_ENU.y = vis_filter.Apply(raw_vis.z * 180/PI + 360*board_imu.attitude_data.yaw_round);
	//this->vision_recv_ENU.y = raw_vis.z * 180/PI + 360*board_imu.attitude_data.yaw_round;
	this->vision_recv_ENU.y = this->yaw_align(this->local_ENU.y, raw_vis.z * 180/PI);
	this->vision_recv_ENU.r = 0;

	
	if (local_g_sample_flag)
	{
		if (local_g_sample_num == 0)
		{
			//local_g_array = (float*)pvPortMalloc(100*sizeof(float));
		}
		local_g_array[local_g_sample_num] = g;
		local_g_sample_num ++;	
		if (local_g_sample_num == 100)
		{
			
			if (fast_variance(local_g_array, local_g_sample_num) < 0.1f)
			{
				local_g_sample_flag = 0;
				this->local_g_mod = fast_ave(local_g_array, local_g_sample_num);
				vPortFree(local_g_array);
			}
			local_g_sample_num = 0;
		}
	}
	else
	{
		
		//this->b_acc = {0,-board_imu.attitude_data.acc[IMU_X_ADDRESS_OFFSET],-board_imu.attitude_data.acc[IMU_Y_ADDRESS_OFFSET],board_imu.attitude_data.acc[IMU_Z_ADDRESS_OFFSET]};
		this->b_acc = {0,-board_imu.ahrs.accelerometer.axis.x,-board_imu.ahrs.accelerometer.axis.y,board_imu.ahrs.accelerometer.axis.z};
		this->w_acc_dir = (this->gimbal_quat_enu)*b_acc*(~this->gimbal_quat_enu);
		this->w_acc.x = this->w_acc_dir.getX()*board_imu.attitude_data.acc_m;
		this->w_acc.y = this->w_acc_dir.getY()*board_imu.attitude_data.acc_m;
		this->w_acc.z = this->w_acc_dir.getZ()*board_imu.attitude_data.acc_m - this->local_g_mod;
		this->w_spd.x += this->w_acc.x*2*board_imu.half_T;
		this->w_spd.y += this->w_acc.y*2*board_imu.half_T;
		this->w_spd.z += this->w_acc.z*2*board_imu.half_T;
		this->w_pos.x += this->w_spd.x*2*board_imu.half_T;
		this->w_pos.y += this->w_spd.y*2*board_imu.half_T;
		this->w_pos.z += this->w_spd.z*2*board_imu.half_T;
		//USB_printf("%.1f,%.1f,%.1f\n",this->w_pos.x,this->w_pos.y,this->w_pos.z);
	}
	
	
	this->local_rate_ENU.p = -board_imu.attitude_data.gyro[IMU_X_ADDRESS_OFFSET]* 180/PI;
	this->local_rate_ENU.r = -board_imu.attitude_data.gyro[IMU_Y_ADDRESS_OFFSET]* 180/PI;
	this->local_rate_ENU.y = board_imu.attitude_data.gyro[IMU_Z_ADDRESS_OFFSET]* 180/PI;
	
	this->vision_send_EDN.p = board_imu.FusionAngle.roll;
	this->vision_send_EDN.r = board_imu.FusionAngle.pitch;
	this->vision_send_EDN.y = board_imu.FusionAngle.yaw;

	this->pitch_compensating = this->pitch_compensating_fac*(r.y*gravity.z - r.z*gravity.y);
	this->yaw_compensating = this->yaw_compensating_fac*(r.x*gravity.y - r.y*gravity.x)/cosf((this->pitch_m.canInfo.pos_dps - this->pit_zero_motor_ang)*3.14/180);
	
	// vision
	//if (this->vision_send_EDN.y != NULL && this->vision_send_EDN.p != NULL)
	//vis_time_match.top(sysTimer_getTimeS()) << (vec2f({this->vision_send_EDN.y, this->vision_send_EDN.p}));
	
//	
//	if (judg_data_1.judg_dat1.JudgeAbout1.cas_sta == 0)
//	{
		//CAS_Sta = uav_gun.fm_motor.onlineFlag;
//	}
//	else
//	{
//		CAS_Sta = judg_data_1.judg_dat1.JudgeAbout1.cas_sta==1?1:0;
//	}
//	board_vision.vis_send_yaw = this->vision_send_EDN.y;
//	board_vision.vis_send_pit = this->vision_send_EDN.p;
//	board_vision.SerialPort_Send();
//	USB_printf("%f,%f,%f,%f\n",this->gimbal_quat_enu.getW(),this->gimbal_quat_enu.getX(),this->gimbal_quat_enu.getY(),this->gimbal_quat_enu.getZ());
}

void UAV_Gimbal::yaw_ctrl()
{

//	local_target_ENU.y = yaw_target_f.calc(local_target_ENU.y);
//	float d_yaw = this->yaw_differ.calc(this->local_target_ENU.y);

//	this->yaw_ff = this->yaw_ff_k[this->now_plan_num]*d_yaw;
//	this->yaw_rate_ff = this->yaw_compensating;

////	this->yaw_classic_pid.Calc(
//	
//	yaw_m.setPosition(this->local_target_ENU.y);
////	yaw_m.setCurrent(this->yaw_compensating);
}

void UAV_Gimbal::pitch_ctrl()
{
//	local_target_ENU.p = pit_target_f.calc(local_target_ENU.p);

//	
//	//this->pit_rate_ff = this->pit_rate_ff_k * sinf((this->local_ENU.p - pit_phy_zero) * PI/180);
//	this->pit_rate_ff = this->pitch_compensating;
//	
//	pitch_m.setPosition(this->local_target_ENU.p);
////	pitch_m.setCurrent(this->pitch_compensating);
}

void UAV_Gimbal::roll_ctrl()
{
	//roll_m.setCurrent(0);
}

void UAV_Gimbal::gimbal_ctrl()
{
<<<<<<< Updated upstream
	/*
	remoter_ctrl,
	vision_ctrl,
	vision_debug,
	cruise,
	*/
//	//if (gim_sta == remoter_ctrl || gim_sta == vision_ctrl || gim_sta == vision_debug || gim_sta == cruise)
//	{
//		local_target_ENU.y = yaw_target_f.calc(local_target_ENU.y);
//		local_target_ENU.p = pit_target_f.calc(local_target_ENU.p);
//	}
	if (gim_sta == vision_ctrl || gim_sta == vision_debug)
=======
	
	if (board_vision.vis_recv_dat.vision_recv_struct.objID == 6 && (this->gim_sta == vision_ctrl || this->gim_sta == vision_debug))
>>>>>>> Stashed changes
	{
		if (vis_catch_sta == catching)
		{
			yaw_target_f.max_spd = yaw_spd_limit[0];
			pit_target_f.max_spd = pit_spd_limit[0];
			local_target_ENU.y = yaw_target_f.calc(local_target_ENU.y);
			local_target_ENU.p = pit_target_f.calc(local_target_ENU.p);
		}
		else
		{
			yaw_target_f.max_spd = yaw_spd_limit[1];
			pit_target_f.max_spd = pit_spd_limit[1];
			yaw_target_f.calc(local_target_ENU.y);
			pit_target_f.calc(local_target_ENU.p);
		}
	}
	else
	{
		yaw_target_f.max_spd = yaw_spd_limit[1];
		pit_target_f.max_spd = pit_spd_limit[1];
		pit_target_f.calc(local_target_ENU.p);
		yaw_target_f.calc(local_target_ENU.y);
	}
	
<<<<<<< Updated upstream
=======
	yaw_target_f.max_spd = yaw_spd_lim[spd_lim_index];
	//pit_target_f.max_spd = pit_spd_lim[spd_lim_index];
	local_target_ENU.y = yaw_target_f.calc(local_target_ENU.y);
	//local_target_ENU.p = pit_target_f.calc(local_target_ENU.p);
	
>>>>>>> Stashed changes
	float d_yaw = this->yaw_differ.calc(this->local_target_ENU.y);
	float d_pit = this->pitch_differ.calc(this->local_target_ENU.p);
	
	
	
	
	
	float w[3][3] = {
		1,                  0,                  -sinf(ENU_euler.y),
		0,  cosf(ENU_euler.x), cosf(ENU_euler.y)*sinf(ENU_euler.x),
		0, -sinf(ENU_euler.x), cosf(ENU_euler.y)*cosf(ENU_euler.x)
	};
	this->W = w;
	
	float real_body_ang_speed[3][1] = {this->local_rate_ENU.p, this->local_rate_ENU.r, this->local_rate_ENU.y};
	this->real_body_angle_speed = real_body_ang_speed;
	this->real_d_euler = W.inv()*this->real_body_angle_speed;
	
	
	this->yaw_classic_pid.Calc(local_target_ENU.y);
	this->pit_classic_pid.Calc(local_target_ENU.p);
	
	float target_d_euler_[3][1] = {d_pit, real_d_euler.data[1][0], d_yaw};
	this->target_d_euler = target_d_euler_;
	this->target_body_angle_speed = W*this->target_d_euler;
	this->yaw_ff = this->yaw_ff_k[this->now_plan_num]*this->target_body_angle_speed.data[2][0];
	this->pit_ff = this->pit_ff_k[this->now_plan_num]*this->target_body_angle_speed.data[0][0];
	
	float dd_yaw = this->yaw_differ2.calc(this->target_body_angle_speed.data[2][0]);
	float dd_pit = this->pitch_differ2.calc(this->target_body_angle_speed.data[0][0]);
	
	this->yaw_rate_ff = this->yaw_compensating + this->yaw_rate_ff_k[this->now_plan_num]*dd_yaw;
	this->pit_rate_ff = this->pitch_compensating + this->pit_rate_ff_k[this->now_plan_num]*dd_pit;
	
	
	
	d_euler_[0][0] = pit_classic_pid.result;
	d_euler_[1][0] = real_d_euler.data[1][0];
	d_euler_[2][0] = yaw_classic_pid.result;
	this->d_euler = d_euler_;
	this->body_angle_speed = W*d_euler;
	
	this->yaw_rate_classic_pid.Calc(this->body_angle_speed.data[2][0]);
	this->pit_rate_classic_pid.Calc(this->body_angle_speed.data[0][0]);
	
	//this->ym_torque = this->yaw_rate_classic_pid.result*cosf((this->pitch_m.canInfo.pos_dps - this->pit_zero_motor_ang)*3.14/180);
	this->ym_torque = this->yaw_rate_classic_pid.result;
	this->pm_torque = this->pit_rate_classic_pid.result;
	
	yaw_m.setCurrent(this->ym_torque);
	pitch_m.setCurrent(this->pm_torque);
}

void UAV_Gimbal::state_machine()
{
	switch (this->gim_sta)
	{
		case init_cali:
			break;
		case remoter_ctrl:
			this->remoter_control();
			board_vision.vis_send_dat.vision_send_struct.lockCommand = 0;
			break;
		case vision_ctrl:
		case vision_debug:
			board_vision.vis_send_dat.vision_send_struct.lockCommand = 1;		
			this->vision_control();
			break;
		case gim_deforce:
			deforce_handler();
			break;
		case cruise:
			
			cruise_ctrl();
			break;
		case return_zero:
			return_zero_ctrl();
			break;
		default:
			break;
	}
}


void UAV_Gimbal::PID_Select()
{
	uint8_t reset = 1;
	switch (this->gim_sta)
	{
		case init_cali:
			break;
		case remoter_ctrl:
			now_plan_num = GIMBAL_MANUAL_PID;
			break;
		case vision_ctrl:
		case vision_debug:
			if (board_vision.vis_recv_dat.vision_recv_struct.objID == 6)
			{
//				if (this->outpost_hit_state >= 1)
//				{
					now_plan_num = GIMBAL_OUTPOST_FOLLOW_PID;
//				}
//				else
//				{
//					now_plan_num = GIMBAL_OUTPOST_CATCH_PID;
//				}
			}
			else
			{
				now_plan_num = GIMBAL_VIS_PID;
			}

			break;
		case cruise:
			now_plan_num = GIMBAL_MANUAL_PID;
			
			break;
		case gim_deforce:
			
			break;
		default:
			break;
	}
#if UAV_GIMBAL_USE_CLASSIC_PID
//	if (board_vision.vis_send_dat.vision_send_struct.buildingShootMode && )
	this->yaw_classic_pid.setPlanIndex(now_plan_num);
	this->yaw_rate_classic_pid.setPlanIndex(now_plan_num);
	this->pit_classic_pid.setPlanIndex(now_plan_num);
	this->pit_rate_classic_pid.setPlanIndex(now_plan_num);

#else	
	this->pit_pid.setParamIndex(now_plan_num,0,now_plan_num,0,reset);
	this->pit_rate_pid.setParamIndex(now_plan_num,0,now_plan_num,0,reset);
	this->yaw_pid.setParamIndex(now_plan_num,0,now_plan_num,0,reset);
	this->yaw_rate_pid.setParamIndex(now_plan_num,0,now_plan_num,0,reset);
#endif
}


void UAV_Gimbal::cruise_ctrl()
{
	//float run_dt = sysTimer_getTimeS() - this->last_run_time;
	float run_dt = 0.002;
	this->local_target_ENU.y = this->local_target_ENU.y + this->yaw_cruise_spd*run_dt;
	this->local_target_ENU.p = this->local_target_ENU.p + this->pit_cruise_spd*run_dt;

	if (this->local_target_ENU.y > this->yaw_limit_h - UAV_GIMBAL_CRUISE_YAW_MARGIM)
	{
		this->yaw_cruise_spd = -UAV_GIMBAL_CRUISE_YAW_SPD;
		this->local_target_ENU.y = this->yaw_limit_h - UAV_GIMBAL_CRUISE_YAW_MARGIM;
	}
	if (this->local_target_ENU.y < this->yaw_limit_l + UAV_GIMBAL_CRUISE_YAW_MARGIM)
	{
		this->yaw_cruise_spd = UAV_GIMBAL_CRUISE_YAW_SPD;
		this->local_target_ENU.y = this->yaw_limit_l + UAV_GIMBAL_CRUISE_YAW_MARGIM;
	}
	if (this->local_target_ENU.p > this->pit_limit_h - UAV_GIMBAL_CRUISE_PIT_MARGIM)
	{
		this->pit_cruise_spd = -UAV_GIMBAL_CRUISE_PIT_SPD;
		this->local_target_ENU.p = this->pit_limit_h - UAV_GIMBAL_CRUISE_PIT_MARGIM;
	}
	if (this->local_target_ENU.p < this->pit_limit_l + UAV_GIMBAL_CRUISE_PIT_MARGIM)
	{
		this->pit_cruise_spd = UAV_GIMBAL_CRUISE_PIT_SPD;
		this->local_target_ENU.p = this->pit_limit_l + UAV_GIMBAL_CRUISE_PIT_MARGIM;
	}
	
}


void UAV_Gimbal::keyboardMouse_ctrl()
{
//	uint8_t last_z = 0;
//	if (last_z == 0 && board_rc.remoter.dbus_key.Z == 1)
//	{
//		board_vision.vis_send_dat.vision_send_struct.buildingShootMode = !board_vision.vis_send_dat.vision_send_struct.buildingShootMode;
//	}
//	last_z = board_rc.remoter.dbus_key.Z;
	if (board_rc.remoter.dbus_key.Z)
	{
		if (board_vision.vis_send_dat.vision_send_struct.buildingShootMode == 0)
		{
			board_led.playMusic(build_voice,3);
		}
		board_vision.vis_send_dat.vision_send_struct.buildingShootMode = 1;
		
	}
	if (board_rc.remoter.dbus_key.X)
	{
		if (board_vision.vis_send_dat.vision_send_struct.buildingShootMode == 1)
		{
			board_led.playMusic(unbuild_voice,3);
		}
		board_vision.vis_send_dat.vision_send_struct.buildingShootMode = 0;
	}
	if (board_rc.remoter.dbus_key.F == 1)
	{
		display5.UI_Flash = 1;
		if (board_rc.remoter.dbus_key.CTRL)
			H7_ctrBoard.force_reboot = 1;
	}
	else
	{
		display5.UI_Flash = 0;
	}
	if (board_rc.remoter.dbus_key.SHIFT == 1 && (gim_sta == vision_ctrl))
	{
		
		
		this->gim_file_str.gim_str.pitch_offset -= board_rc.remoter.rc.ch[7]*UAV_GIMBAL_REMOTOR_OFFSET_SENS;
		this->gim_file_str.gim_str.yaw_offset += board_rc.remoter.rc.ch[6]*UAV_GIMBAL_REMOTOR_OFFSET_SENS;
		
		
		if(board_rc.remoter.dbus_key.C == 1)
		{
			this->gim_file_str.gim_str.pitch_offset = SET_PIT_OFFSET;
			this->gim_file_str.gim_str.yaw_offset = SET_YAW_OFFSET;
		}
		LIMIT_MIN_MAX(this->gim_file_str.gim_str.pitch_offset, -UAV_PITCH_MAX_OFFSET, UAV_PITCH_MAX_OFFSET);  
		LIMIT_MIN_MAX(this->gim_file_str.gim_str.yaw_offset, -UAV_YAW_MAX_OFFSET, UAV_YAW_MAX_OFFSET);  
//		board_vision.vis_send_dat.vision_send_struct.yaw_offset = this->gim_file_str.gim_str.yaw_offset;
//		board_vision.vis_send_dat.vision_send_struct.pitch_offset = this->gim_file_str.gim_str.pitch_offset;
	}
}

void UAV_Gimbal::return_zero_ctrl()
{
	this->yaw_tar.x = this->zero_yaw;
	this->yaw_tar.v = 0;
	this->pit_tar.x = 0;
	this->pit_tar.v = 0;

	if (this->rt0_state == 0)
	{
		MotionState yaw_now;
		MotionState pit_now;
		yaw_now.x = this->local_ENU.y;
		yaw_now.v = this->local_rate_ENU.y;
		pit_now.x = this->local_ENU.p;
		pit_now.v = this->local_rate_ENU.p;
		this->yaw_path_plan.start_plan(0.5, yaw_now);
		this->pit_path_plan.start_plan(0.5, pit_now);
		
		this->rt0_state = 1;
	}
	else if (this->rt0_state == 1)
	{
		uint8_t a, b;
		a = this->yaw_path_plan.plan();
		b = this->pit_path_plan.plan();
		
		this->local_target_ENU.y = this->yaw_path_plan.M_StateNow.x;
		this->local_target_ENU.p = this->pit_path_plan.M_StateNow.x;
		
		if (a && b)
		{
			this->rt0_state = 2;
		}
		
	}

	
}

void UAV_Gimbal::state_change()
{
	board_vision.vis_send_dat.vision_send_struct.spinCommand = judg_data_1.judg_dat1.JudgeAbout1.outPostSpin;
	//board_vision.vis_send_dat.vision_send_struct.spinCommand = 1;
	uint8_t A_Tick = 0;
	static uint8_t last_A = 0;
	if (last_A == 0 && board_rc.remoter.dbus_key.Q == 1)
	{
		A_Tick = 1;
	}
	last_A = board_rc.remoter.dbus_key.Q;

	
	
	this->Cruise_Block_Flag = this->judg_data_1.judg_dat1.JudgeAbout1.Cruise_Bolck;
	
	this->PID_Select();
	keyboardMouse_ctrl();
	//remoter shift mode of building shoot
	
	if (board_rc.remoter.main_channels.thr > 300)
	{
		board_vision.vis_send_dat.vision_send_struct.buildingShootMode = 1;
	}
	if (board_rc.remoter.main_channels.thr < -300)
	{
		board_vision.vis_send_dat.vision_send_struct.buildingShootMode = 0;
	}
	

	if ((H7_ctrBoard.deforceFlag || H7_ctrBoard.pw_voltage < 19) && this->gim_sta != gim_deforce)
	{
#if USE_GIM_FILE_IF
		gimbal.gim_file.write(gimbal.gim_file_str.data, sizeof(gimbal.gim_file_str));
		while (gimbal.gim_file.file_busy())
		{
			osDelay(1);
		}
#endif
		this->gim_sta_before_deforce = this->gim_sta;
		this->gim_sta = gim_deforce;
	}
	
	
	
	switch (this->gim_sta)
	{
		case init_cali:
			this->gim_sta = return_zero;
		case remoter_ctrl:
			
			if (board_vision.vis_online && (board_rc.remoter.dbus_joy.SW1 == RC::Up || board_rc.remoter.Right_jump) && board_vision.vis_recv_dat.vision_recv_struct.no_Obj == 0)
			{
				this->gim_sta = vision_ctrl;
				if (board_vision.vis_recv_dat.vision_recv_struct.objID == 8)
				{
					//base_hit_pit = this->vision_recv_ENU.p;
					//base_hit_pit = this->local_ENU.p;
				}
				board_led.playMusic(lock_voice,7);
			}
			else if (board_vision.vis_online && board_rc.remoter.dbus_joy.SW1 == RC::Down && board_vision.vis_recv_dat.vision_recv_struct.no_Obj == 0)
			{
				this->gim_sta = vision_debug;
				board_led.playMusic(lock_voice,7);
			}
			else if (A_Tick == 1 || board_rc.remoter.main_channels.rud > 300)
			{
//				if (!this->Cruise_Block_Flag)
//				{
					this->gim_sta = cruise;
//					this->gim_sta = remoter_ctrl;
//				}
				
			}
			break;
		case vision_ctrl:
			if (!(board_vision.vis_online && (board_rc.remoter.dbus_joy.SW1 == RC::Up || board_rc.remoter.Right_jump) && board_vision.vis_recv_dat.vision_recv_struct.no_Obj == 0))
			{
<<<<<<< Updated upstream
=======
				aim_sta = catching;
				this->outpost_hit_state = 0;
>>>>>>> Stashed changes
				this->gim_sta = remoter_ctrl;
				vis_catch_sta = catching;
			}
			
			break;
		case vision_debug:
			if (!(board_vision.vis_online && board_rc.remoter.dbus_joy.SW1 == RC::Down && board_vision.vis_recv_dat.vision_recv_struct.no_Obj == 0))
			{
<<<<<<< Updated upstream
=======
				aim_sta = catching;
				this->outpost_hit_state = 0;
>>>>>>> Stashed changes
				this->gim_sta = remoter_ctrl;
				vis_catch_sta = catching;
			}
			
			break;
		case gim_deforce:
			if (!H7_ctrBoard.deforceFlag && H7_ctrBoard.pw_voltage > 19)
			{
				if (board_rc.remoter.main_channels.rud < -400)
				{
					this->check_flag = 1;
				}
				if (board_rc.remoter.main_channels.rud > 400)
				{
					this->check_flag = 0;
				}
				this->gim_sta = this->gim_sta_before_deforce;
#if USE_GIM_FILE_IF
				gimbal.gim_file.read(gimbal.gim_file_str.data, sizeof(gimbal.gim_file_str));
				while (gimbal.gim_file.file_busy())
				{
					osDelay(1);
				}
#endif
			}			
			break;
		case cruise:
			if (board_vision.vis_online && board_vision.vis_recv_dat.vision_recv_struct.no_Obj == 0)
			{
				this->gim_sta = vision_ctrl;
			}
			if (A_Tick == 1 || board_rc.remoter.main_channels.rud < -300)
			{
				
				this->gim_sta = return_zero;
			}

			break;
		case return_zero:
			if (this->rt0_state == 2)
			{
				rt0_state = 0;
				this->gim_sta = remoter_ctrl;

			}
			break;
		default:
			break;
	}
	

	
}

void UAV_Gimbal::ComSend()
{
	this->ComSendCnt++;
	if (ComSendCnt == COM_SEND_FREQ_DIV)
	{
		ComSendCnt = 0;

		display5.distance = board_vision.vis_recv_dat.vision_recv_struct.distance/100;
		display5.ENEMY_ID = board_vision.vis_recv_dat.vision_recv_struct.objID;
		display5.fireDecision = board_vision.vis_recv_dat.vision_recv_struct.beat;
		//display5.rotor_state = uav_gun.RotorState;
		display5.vision_state = (gim_sta == vision_ctrl || gim_sta == vision_debug)?1:0;
		display5.building_mod = board_vision.vis_send_dat.vision_send_struct.buildingShootMode;
		display6.vis_yaw = this->vision_recv_ENU.y  - local_ENU.y;
		display6.vis_pit = this->vision_recv_ENU.p - local_ENU.p;
		state_about.CAS_State = CAS_Sta;
		state_about.NUC_Online = this->check_flag ? 1:board_vision.vis_online;
		
		//state_about.PS_Lock = uav_gun.LockFlag;
		


		if (sysTimer_getTimeS()<2)
		{
			display5.UI_Flash = 1;
		}
		switch (ComSendRingId)
		{
			case 0:
				canTx(display5.data, &hfdcan1, 0x104);
				ComSendRingId++;
				break;
			case 1:
				canTx(display6.data, &hfdcan1, 0x105);
				ComSendRingId++;
				break;
			case 2:
				canTx(state_about.data, &hfdcan1, 0x106);
				ComSendRingId++;
				break;
			default:
				ComSendRingId = 0;
				break;

		}
		

	}
}

void UAV_Gimbal::update()
{
    this->observer();
	
	this->state_change();
	this->state_machine();
	
	this->ComSend();
	this->limit_check();
//	this->yaw_ctrl();
//	this->pitch_ctrl();
//	this->roll_ctrl();
	this->gimbal_ctrl();
	
	
}


void UAV_Gimbal::deforce_handler()
{
	
	this->local_target_ENU = this->local_ENU;
}


void UAV_Gimbal::remoter_control()
{
	this->local_target_ENU.p += board_rc.remoter.main_channels.ele*UAV_GIMBAL_REMOTER_SENS;
	this->local_target_ENU.p -= UAV_GIMBAL_MOUSE_SENS*board_rc.remoter.mouse.y;
	this->local_target_ENU.y -= board_rc.remoter.main_channels.ail*UAV_GIMBAL_REMOTER_SENS;
	this->local_target_ENU.y -= UAV_GIMBAL_MOUSE_SENS*board_rc.remoter.mouse.x;      
}


void UAV_Gimbal::vision_control()
{
	this->acceptable_vis_err = atanf(10 / board_vision.vis_recv_dat.vision_recv_struct.distance) * 180/3.14;
	
	if (fabsf(this->local_ENU.y - this->vision_recv_ENU.y) <= this->acceptable_vis_err && fabsf(this->local_ENU.p - this->vision_recv_ENU.p) <= this->acceptable_vis_err)
		this->vis_catch_sta = following;
	
	
	
	if (board_vision.vis_recv_dat.vision_recv_struct.objID == 8)
	{
		static float base_yaw = 0;
		base_hit_pit_offset += board_rc.remoter.main_channels.ele*UAV_GIMBAL_BASE_HIT_REMOTER_SENS;
		base_hit_yaw_offset -= board_rc.remoter.main_channels.ail*UAV_GIMBAL_BASE_HIT_REMOTER_SENS;
		
		if (board_rc.remoter.dbus_key.CTRL)
		{
			base_hit_pit_offset -= UAV_GIMBAL_BASE_HIT_MOUSE_SENS*board_rc.remoter.mouse.y;
			base_hit_yaw_offset -= UAV_GIMBAL_BASE_HIT_MOUSE_SENS*board_rc.remoter.mouse.x;
		}
		
		static uint8_t last_a, last_d, last_w, last_s;
		if (last_a == 0 && board_rc.remoter.dbus_key.A)
			base_hit_yaw_offset += UAV_GIMBAL_BASE_HIT_YAW_OFFSET_UNIT;
			
		if (last_d == 0 && board_rc.remoter.dbus_key.D)
			base_hit_yaw_offset -= UAV_GIMBAL_BASE_HIT_YAW_OFFSET_UNIT;
			
		if (last_w == 0 && board_rc.remoter.dbus_key.W)
			base_hit_pit_offset += UAV_GIMBAL_BASE_HIT_PIT_OFFSET_UNIT;
			
		if (last_s == 0 && board_rc.remoter.dbus_key.S)
			base_hit_pit_offset -= UAV_GIMBAL_BASE_HIT_PIT_OFFSET_UNIT;
		
		
		last_a = board_rc.remoter.dbus_key.A;
		last_d = board_rc.remoter.dbus_key.D;
		last_w = board_rc.remoter.dbus_key.W;
		last_s = board_rc.remoter.dbus_key.S;
		
		base_hit_pit = base_pit_vis_filter.Apply(this->vision_recv_ENU.p);
		this->local_target_ENU.p = base_hit_pit + base_hit_pit_offset;
		base_yaw = base_yaw_vis_filter.Apply(this->vision_recv_ENU.y);
		this->local_target_ENU.y = base_yaw + base_hit_yaw_offset;
	}
	else
	{
		
		
		if (board_vision.vis_recv_dat.vision_recv_struct.objID == 6)
		{
			if (board_rc.remoter.dbus_key.CTRL)
				outpost_pitch_offset -= UAV_GIMBAL_BASE_HIT_MOUSE_SENS*board_rc.remoter.mouse.y;
			
			float now_outpost_yaw_err = fabsf(this->vision_recv_ENU.y - this->local_ENU.y);
			if (now_outpost_yaw_err < OUTPOST_STATE_CHANGE_ERR && last_outpost_yaw_err > OUTPOST_STATE_CHANGE_ERR)
				this->outpost_hit_state++;
			
			if (now_outpost_yaw_err > 5)
				this->outpost_hit_state = 0;
			
			last_outpost_yaw_err = now_outpost_yaw_err;
			
			LIMIT_MIN_MAX(outpost_pitch_offset, -UAV_PITCH_MAX_OFFSET, UAV_PITCH_MAX_OFFSET);
			this->local_target_ENU.p = this->vision_recv_ENU.p + outpost_pitch_offset;
		}
		else
		{
			if (board_rc.remoter.dbus_key.CTRL)
				ground_pitch_offset -= UAV_GIMBAL_BASE_HIT_MOUSE_SENS*board_rc.remoter.mouse.y;
			
			LIMIT_MIN_MAX(ground_pitch_offset, -UAV_PITCH_MAX_OFFSET, UAV_PITCH_MAX_OFFSET);
			this->local_target_ENU.p = this->vision_recv_ENU.p + ground_pitch_offset;
		}
		
		this->local_target_ENU.y = this->vision_recv_ENU.y;
	}
}

void UAV_Gimbal::limit_check()
{
	this->yaw_margin_p = this->yaw_m.canInfo.angle_f - YAW_MOTOR_LIMIT_H;
	this->yaw_margin_n = this->yaw_m.canInfo.angle_f - YAW_MOTOR_LIMIT_L; 
	this->pit_margin_p = (PIT_MOTOR_LIMIT_H - this->pitch_m.canInfo.pos_dps);
	this->pit_margin_n = (PIT_MOTOR_LIMIT_L - this->pitch_m.canInfo.pos_dps);
	
	yaw_limit_h = this->local_ENU.y + this->yaw_margin_p;
	yaw_limit_l = this->local_ENU.y + this->yaw_margin_n;
	pit_limit_h = this->local_ENU.p + this->pit_margin_p;
	pit_limit_l = this->local_ENU.p + this->pit_margin_n;
	
	this->zero_yaw = (yaw_limit_h + yaw_limit_l)/2;

	
//	LIMIT_MIN_MAX (this->local_target_ENU.y, yaw_limit_l, yaw_limit_h);
	LIMIT_MIN_MAX (this->local_target_ENU.p, pit_limit_l, pit_limit_h);
}







