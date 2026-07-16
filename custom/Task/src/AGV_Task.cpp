#include "AGV_Task.h"
#include "math.h"
#include "sbus.h"
#include "vision_task.h"
#include "frame_can.h"
wheelGroup_Init_Struct chassis_wg_init[3] = {
	{0x0B,0x0C,CAN1,CAN1,0,185*AGV_PI/180},
	{0x15,0x16,CAN3,CAN3,1,65*AGV_PI/180},
	{0x1f,0x20,CAN2,CAN2,2,125*AGV_PI/180},
};
agvTask agv = agvTask(chassis_wg_init);
uint32_t agv_task_buf[AGV_TASK_SIZE];
float power_on_tim = 0, power_v;
uint8_t send_dat[8] = {0,1,2,3,4,5,6,7};
void agv_task_callback(void const* argument)
{
//	agv.wg_l.init_param();
//	agv.wg_r.init_param();
//	agv.wg_b.init_param();
	while (H7_ctrBoard.pw_voltage < 19)
	{
		can_send(&hfdcan1,0x201,send_dat,8);
		osDelay(1);

	}
	osDelay(500);
	while(1)
	{
		if (power_v < 10 && H7_ctrBoard.pw_voltage > 10)
		{
			power_on_tim = sysTimer_getTimeS();
			
		}
		if (power_v > 10 && H7_ctrBoard.pw_voltage < 10)
		{
			H7_ctrBoard.force_reboot = 1;
			
		}
		power_v = H7_ctrBoard.pw_voltage;
		board_vision.vis_online_check();
		agv.update();
		osDelay(2);
	}
}


void wheel_group::init_param()
{
	
	rudder_inner.setPlanNum(1);
	rudder_inner.paramPtr = rudder_inner_param;
	rudder_inner.fbValuePtr[0] = &rud_m.status.speed;
//		
	rudder_outer.setPlanNum(1);
	rudder_outer.paramPtr = rudder_outer_param;
	rudder_outer.fbValuePtr[0] = &rud_m.status.position;
//		
	wheel_inner.setPlanNum(1);
	wheel_inner.paramPtr = wheel_inner_param;
	wheel_inner.fbValuePtr[0] = &whe_m.status.speed;
	
	wheel_inner_pid.setBasePidArray(&wheel_inner_pid_param,1);
	wheel_inner_pid.setFfValueArray(&wheel_inner_Ff, 1);
	wheel_inner_pid.setParamIndex(0,0,0,0);
	
	rudder_inner_pid.setBasePidArray(&rudder_inner_pid_param,1);
	rudder_inner_pid.setFfValueArray(&rudder_inner_Ff, 1);
	rudder_inner_pid.setParamIndex(0,0,0,0);
	
	rudder_outer_pid.setBasePidArray(&rudder_outer_pid_param,1);
	rudder_outer_pid.setFfValueArray(&rudder_outer_Ff, 1);
	rudder_outer_pid.setParamIndex(0,0,0,0);
	
	whe_m.speedController = &wheel_inner_pid;
	rud_m.speedController = &rudder_inner_pid;
	rud_m.angleController = &rudder_outer_pid;
}
float angt, spdt;

void chease_2d(float *x, float *y, float tx, float ty, float spd)
{
	float now_x = *x;
	float now_y = *y;
	float k = (ty - now_y)/(tx - now_x);
	float m = sqrt(1+k*k);
	float x_spd = spd/m;
	float y_spd = spd*k/m;
	*x = LIMIT(tx, *x-x_spd, *x+x_spd);
	*y = LIMIT(ty, *y-y_spd, *y+y_spd);
}

void agvTask::update()
{
	
//	wg_b.rud_m.set_pos(angt);
	if (wg_b.align_flag && wg_l.align_flag && wg_r.align_flag)
	{
		if (board_rc.remoter.sbus_joy.SWC ==RC::Up && sysTimer_getTimeS() - board_vision.vis_unpack_tim < 0.5)
		{
			agv_vx = vision.vx*7;
			agv_vy = -vision.vy*7;
//			chease_2d(&agv_vx, &agv_vy,  vision.vx*10, vision.vy*10, AGV_SPD_MOV_D);
			
			agv_omega = -vision.yaw_gyro*7;
		}
		else
		{
			if (board_rc.remoter.sbus_joy.SWD == RC::Up)
			{
				agv_vx = board_rc.remoter.main_channels.ele*5/660;
				agv_vy = board_rc.remoter.main_channels.ail*5/660;
				agv_omega = board_rc.remoter.main_channels.rud*10/660;
			}
			else
			{
				agv_vx = board_rc.remoter.main_channels.ele*10/660;
				agv_vy = board_rc.remoter.main_channels.ail*10/660;
				agv_omega = board_rc.remoter.main_channels.rud*10/660;
			}
		}
		
		
		vel_norm = sqrt(agv_vx*agv_vx + agv_vy*agv_vy);
		float tmp_ang = atan2(agv_vy,agv_vx);
		vel_ang = tmp_ang;
		
		
		
		real_vx = agv_vx;
		real_vy = agv_vy;
		
		
		
		if (board_rc.remoter.sbus_joy.SWB == RC::Up || (vision.global == 1 && board_rc.remoter.sbus_joy.SWC ==RC::Up && sysTimer_getTimeS() - board_vision.vis_unpack_tim < 0.5))
		{
			lf_b.ctrl(100);
			lf_r.ctrl(100);
			lf_l.ctrl(100);
		}
		else
		{
			lf_b.ctrl(0);
			lf_r.ctrl(0);
			lf_l.ctrl(0);
		}
	//		angt = (board_rc.remoter.main_channels.thr + 760)*100/(2*760);
	//		lf_b.ctrl(angt);
	//		lf_r.ctrl(angt);
	//		lf_l.ctrl(angt);
		static uint8_t last_global;
		if (last_global != 2&&vision.global == 2)
		{
			wg_b.start_align();
			wg_r.start_align();
			wg_l.start_align();
		}
		last_global = vision.global;
		static uint8_t last_vel_enable;
		uint8_t vel_enable = wg_b.rudder_ready&wg_l.rudder_ready&wg_r.rudder_ready;
//		wg_b.vel_enable = vel_enable;
//		wg_r.vel_enable = vel_enable;
//		wg_l.vel_enable = vel_enable;
		if (mode == stop)
		{
			if (vel_norm > AGV_SLOW_SPD)
			{
				mode = slow;
			}
		}
		if (mode == slow)
		{
			if (!last_vel_enable && vel_enable)
			{
				if (vel_norm > AGV_NORMAL_SPD)
				{
					mode = normal;
				}
				else if (vel_norm < AGV_SLOW_SPD)
				{
					mode = stop;
				}
			}
		}
		if (mode == normal)
		{
			if (vel_norm < AGV_NORMAL_SPD)
			{
				mode = slow;
			}
		}
		if (mode != stop)
		{
			last_vx = agv_vx;
			last_vy = agv_vy;
			//last_omega = agv_omega;
		}
		last_vel_enable = vel_enable;
//		if (vel_norm > AGV_NORMAL_SPD)
//		{
//			mode = normal;
//			last_vx = agv_vx;
//			last_vy = agv_vy;
//			last_omega = agv_omega;
//		}
//		else if (vel_norm > AGV_SLOW_SPD)
//		{
//			mode = slow;
//			last_vx = agv_vx;
//			last_vy = agv_vy;
//			last_omega = agv_omega;
//		}
//		else
//		{
//			mode = stop;
//		}
		uint8_t only_omega = fabsf(agv_omega) > 1;
		if (only_omega)
		{
			last_omega = agv_omega;
		}
		if (mode == stop)
		{
			
			wg_b.ctrl(last_vx/AGV_WHEEL_R*30/AGV_PI,last_vy/AGV_WHEEL_R*30/AGV_PI-last_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI, AGV_RUDDER_MOVE_RECOVER, AGV_SPD_MOV_SMOOTHD, 
			only_omega);
			wg_l.ctrl(last_vx/AGV_WHEEL_R*30/AGV_PI+SIN_60*last_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI,last_vy/AGV_WHEEL_R*30/AGV_PI+0.5*last_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI, AGV_RUDDER_MOVE_RECOVER, AGV_SPD_MOV_SMOOTHD, 
			only_omega);
			wg_r.ctrl(last_vx/AGV_WHEEL_R*30/AGV_PI-SIN_60*last_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI,last_vy/AGV_WHEEL_R*30/AGV_PI+0.5*last_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI, AGV_RUDDER_MOVE_RECOVER, AGV_SPD_MOV_SMOOTHD,
			only_omega);
		}
		else if (mode == slow)
		{
			wg_b.ctrl(agv_vx/AGV_WHEEL_R*30/AGV_PI,agv_vy/AGV_WHEEL_R*30/AGV_PI-agv_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI, AGV_RUDDER_MOVE_SMOOTHD, AGV_SPD_MOV_SMOOTHD, 
			vel_enable);
			wg_l.ctrl(agv_vx/AGV_WHEEL_R*30/AGV_PI+SIN_60*agv_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI,agv_vy/AGV_WHEEL_R*30/AGV_PI+0.5*agv_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI, AGV_RUDDER_MOVE_SMOOTHD, AGV_SPD_MOV_SMOOTHD, 
			vel_enable);
			wg_r.ctrl(agv_vx/AGV_WHEEL_R*30/AGV_PI-SIN_60*agv_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI,agv_vy/AGV_WHEEL_R*30/AGV_PI+0.5*agv_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI, AGV_RUDDER_MOVE_SMOOTHD, AGV_SPD_MOV_SMOOTHD,
			vel_enable);
		}
		else
		{
			wg_b.ctrl(agv_vx/AGV_WHEEL_R*30/AGV_PI,agv_vy/AGV_WHEEL_R*30/AGV_PI-agv_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI, AGV_RUDDER_MOVE_D, AGV_SPD_MOV_D, 
			vel_enable);
			wg_l.ctrl(agv_vx/AGV_WHEEL_R*30/AGV_PI+SIN_60*agv_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI,agv_vy/AGV_WHEEL_R*30/AGV_PI+0.5*agv_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI, AGV_RUDDER_MOVE_D, AGV_SPD_MOV_D, 
			vel_enable);
			wg_r.ctrl(agv_vx/AGV_WHEEL_R*30/AGV_PI-SIN_60*agv_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI,agv_vy/AGV_WHEEL_R*30/AGV_PI+0.5*agv_omega*AGV_CHASSIS_R/AGV_WHEEL_R*30/AGV_PI, AGV_RUDDER_MOVE_D, AGV_SPD_MOV_D,
			vel_enable);
		}
		
	}
	else
	{
//		lf_b.ctrl(angt);
//		lf_r.ctrl(angt);
//		lf_l.ctrl(angt);
//		wg_b.ctrl(0,0);
//		wg_l.ctrl(0,0);
//		wg_r.ctrl(0,0);
		wg_b.ctrl(0,0, AGV_RUDDER_MOVE_SMOOTHD, AGV_SPD_MOV_SMOOTHD, 1);
		wg_l.ctrl(0,0, AGV_RUDDER_MOVE_SMOOTHD, AGV_SPD_MOV_SMOOTHD, 1);
		wg_r.ctrl(0,0, AGV_RUDDER_MOVE_SMOOTHD, AGV_SPD_MOV_SMOOTHD, 1);
	}
}

void agvLift::ctrl(float percent)
{
	percent = LIMIT(percent,0,100);
	if (!H7_ctrBoard.deforceFlag)
	{
		if (now_persent < percent)
		{
			now_persent += AGV_LIFT_MOVE_D;
		}
		if (now_persent > percent)
		{
			now_persent -= AGV_LIFT_MOVE_D;
		}
	}
	now_persent = LIMIT(now_persent,0,100);
	this->target_ang = AGV_LIFT_DIR * (AGV_LIFT_SAFE_ANG + now_persent * AGV_LIFT_ANG_RNG/100); 
//	motor.set_pos(this->target_ang);
	if (this->align_if)
	{
//		percent = LIMIT(percent,0,100);
//		this->target_ang = AGV_LIFT_DIR * (AGV_LIFT_SAFE_ANG + percent * AGV_LIFT_ANG_RNG/100); 
		if (wait_cnt < 0xFF)
		{
			wait_cnt++;
			motor.set_cur(0);
		}
		else if(wait_cnt < 0x1FF)
		{
			wait_cnt++;
//			percent = LIMIT(percent,0,100);
//			this->target_ang = AGV_LIFT_DIR * (AGV_LIFT_SAFE_ANG + percent * AGV_LIFT_ANG_RNG/100); 
			motor.set_pos(0);
		}
		else
		{
			motor.set_pos(this->target_ang);
		}
	}
	else if(motor.online_flag && !H7_ctrBoard.deforceFlag)
	{
		
		motor.set_cur(AGV_LIFT_DIR*AGV_LIFT_CALI_CUR);
		
		
		if (fabsf(motor.status.speed) <= AGV_LIFT_LOCK_SPD)
		{
			
			if (this->lock_cnt < AGV_LIFT_LOCK_CNT)
			{
				this->lock_cnt++;
			}
			else
			{
				
				this->release_cnt++;
				if (this->release_cnt >= AGV_LIFT_RELEASE_CNT)
				{
					motor.set_orgin();
					this->align_if = 1;
				}
				else
				{
					motor.set_cur(0);
				}
			}
		}
		else
		{
			if (this->lock_cnt > 0)
			{
				this->lock_cnt--;
			}
		}
	}
	else if(!motor.online_flag && !this->align_if)
	{
		if (H7_ctrBoard.pw_voltage > 10 && (sysTimer_getTimeS() - power_on_tim > 5))
		{
			H7_ctrBoard.force_reboot = 1;
		}

	}
}
float wrapToPi(float angle)
{
    angle = fmodf(angle + AGV_PI, 2 * AGV_PI);
    if (angle < 0)
        angle += 2 * AGV_PI;
    return angle - AGV_PI;
}
void steerWheelOpt(float Vx, float Vy, float curr_ang, float *out_ang, float *out_spd)
{
    float spd = sqrtf(Vx * Vx + Vy * Vy);
    if (spd < 1e-6f)
    {
        *out_ang = curr_ang;
        *out_spd = 0;
        return;
    }

    float theta = atan2f(Vy, Vx);
    theta = wrapToPi(theta);

    float ang1 = theta;
    float spd1 = spd;

    float ang2 = wrapToPi(theta - AGV_PI);
    float spd2 = -spd;

    // 计算到当前角度的最短差
    float d1 = wrapToPi(ang1 - curr_ang);
    float d2 = wrapToPi(ang2 - curr_ang);

    if (fabsf(d1) <= fabsf(d2))
    {
        *out_ang = ang1;
        *out_spd = spd1;
    }
    else
    {
        *out_ang = ang2;
        *out_spd = spd2;
    }
}
float tspd, wspd, dbug_f = 0;
#include <math.h>

// 确保 PI 定义（如果你的 AGV_PI 不是 3.1415926 就用你自己的）
#ifndef AGV_PI
#define AGV_PI 3.1415926535f
#endif

// 工具函数：角度限制到 [-PI, PI]，你原来没有，我加在这里不影响结构


void wheel_group::ctrl(float vx, float vy, float rud_spd, float whe_acc, uint8_t vel_enable_)
{
	this->vel_enable = vel_enable_;
	if (this->align_flag)
    {
		if (!H7_ctrBoard.deforceFlag)
		{
			this->target_vx = vx;
			this->target_vy = vy;

			this->vel = sqrt(vx*vx + vy*vy);
			
			float target_ang = this->ang;
			
			// 1. 计算期望角度 + 偏移
			if (this->vel != 0)
			{
				target_ang = atan2(vy, vx) + this->ang_offset;
			}

			// ===================== 【核心：最短路径舵角解算】 =====================
			// 生成两个候选角度：原方向 / 反向（转速反转）
			this->d_ang = target_ang - this->r_ang;
			int16_t over_cnt = (int)(this->d_ang/AGV_PI);
			this->vel = pow(-1, fabs(over_cnt))*this->vel;
			target_ang -= over_cnt*AGV_PI;
			if (target_ang - this->r_ang > AGV_PI/2)
			{
				target_ang -= AGV_PI;
				this->vel = -this->vel;
			}
			if (target_ang - this->r_ang < -AGV_PI/2)
			{
				target_ang += AGV_PI;
				this->vel = -this->vel;
			}
			this->ang = target_ang;

			// ====================================================================

			// 输出舵角
			float tmp_r_ang = this->ang;
			this->d_r_ang = tmp_r_ang - this->r_ang;
			this->r_ang = LIMIT(tmp_r_ang,this->r_ang-rud_spd,this->r_ang+rud_spd);
			if (fabs(r_ang-this->ang)<AGV_RUDDER_MIN_ERR)
			{
				rudder_ready = 1;
				if (vel_enable)
				{
					this->r_vel = LIMIT(this->vel, this->r_vel-whe_acc, this->r_vel+whe_acc);
				}
				else
				{
					//this->r_vel = 0;
					this->r_vel = LIMIT(0, this->r_vel-AGV_STOP_ACC, this->r_vel+AGV_STOP_ACC);
				}
			}
			else
			{
				rudder_ready = 0;
				this->r_vel = LIMIT(0, this->r_vel-AGV_STOP_ACC, this->r_vel+AGV_STOP_ACC);
				//this->r_vel = 0;
			}
			

			
			this->rud_m_spd = this->rud_m.status.speed;
			this->whe_m_spd = AGV_WHEEL_RATIO *(10*this->r_vel + AGV_RUD_WHEEL_RATIO*this->rud_m_spd);
			this->rud_m_ang = AGV_RUD_RATIO * this->r_ang * 180.0f / AGV_PI;

			this->whe_m.set_spd(this->whe_m_spd);
			this->rud_m.set_pos(this->rud_m_ang);
		}
		
    }
    else
    {
        if (this->whe_m.online_flag && this->rud_m.online_flag)
        {
			if (!H7_ctrBoard.deforceFlag)
			{
				if (start_cnt > 0xf0)
				{
					uint8_t hall_value = align_hall.value();

					if (this->align_start_flag)
					{
						if (this->set_zero_flag == 0)
							d_r_ang += 0.5f;

						this->rud_m.set_pos(d_r_ang);

						this->rud_m_spd = this->rud_m.status.speed;
						this->whe_m_spd = AGV_WHEEL_RATIO *(0 + AGV_RUD_WHEEL_RATIO*this->rud_m_spd);
						this->whe_m.set_spd(this->whe_m_spd);

						if (last_hall && !hall_value)
						{
							this->set_zero_flag = 1;
						}
						if (this->set_zero_wait_cnt == 500)
						{
							this->rud_m.set_orgin();
							this->align_flag = 1;
							r_ang = 0;
						}
						else if(this->set_zero_flag)
						{
							this->set_zero_wait_cnt++;
						}
						last_hall = hall_value;
					}
					else
					{
						this->align_start_flag = 1;
						//d_r_ang = rud_m.status.position;
					}
				}
				else
				{
					if (start_cnt == 0x0f)
					{
						this->rud_m.set_orgin();
					}
					else
					{
						this->rud_m.set_cur(0);
						this->whe_m.set_cur(0);
					}
					start_cnt++;
					
				}
			}
        }
        else if (!this->align_flag)
        {
			if (H7_ctrBoard.pw_voltage > 10 && (sysTimer_getTimeS() - power_on_tim > 5))
			{
				H7_ctrBoard.force_reboot = 1;
			}

        }
    }
}

void wheel_group::start_align()
{
	this->start_cnt = 0;
	this->align_start_flag = 0;
	this->align_flag = 0;
	this->last_hall = 0;
	this->d_r_ang = 0;
	this->r_ang = 0;
	this->d_ang = 0;
	this->set_zero_flag = 0;
	this->set_zero_wait_cnt = 0;
	
}
// ===================== 【修改后的函数】 =====================
void wheel_group::ctrl(float vx, float vy)
{
    align_hall.value();
//    this->wheel_spd_err = this->wheel_inner_pid.err;
//    this->rudder_spd_err = this->rudder_inner_pid.err;
//    this->rudder_ang_err = this->rudder_outer_pid.err;

    if (this->align_flag)
    {
        this->target_vx = vx;
        this->target_vy = vy;

        this->vel = sqrt(vx*vx + vy*vy);
		if (this->rest_flag == 0)
		{
			if (fabsf(this->vel) < AGV_RUDDER_STOP_SPD)
			{
				stop_cnt++;
			}
			else
			{
				if(stop_cnt>0)
					stop_cnt--;
			}
			if (stop_cnt > AGV_STOP_CNT)
			{
				stop_cnt = 0;
				this->rest_flag = 1;
			}
		}
		else if (this->rest_flag == 1)
		{
			//static uint8_t last_rudder_ready;
			if (rudder_ready)
			{
//				if (fabsf(this->vel) > MAX(AGV_RUDDER_START_SPD, AGV_RUDDER_STOP_SPD))
//				{
//					this->rest_flag = 0;
//				}
//				else if(fabsf(this->vel) < AGV_RUDDER_DEATHZOON_SPD)
//				{
//					this->rest_cnt++;
//				}
//				else
//				{
//					if (this->rest_cnt > 0)
//						this->rest_cnt--;
//				}
//				if (this->rest_cnt > AGV_REST_CNT)
//				{
//					rest_cnt = 0;
//					//this->rest_flag = 2;
//				}
			}
		}
		else
		{
			if (fabsf(this->vel) > AGV_RUDDER_START_SPD )
			{
				move_cnt++;
			}
			else
			{
				if (move_cnt > 0)
					move_cnt--;
			}
			if (move_cnt > AGV_START_CNT)
			{
				move_cnt = 0;
				this->rest_flag = 1;
			}
		}
		
		
        if (this->rest_flag == 0)//行驶模式，采用较大的舵向和速度变化率
        {
            // 1. 计算期望角度 + 偏移
            float target_ang = atan2(vy, vx) + this->ang_offset;

            // ===================== 【核心：最短路径舵角解算】 =====================
            // 生成两个候选角度：原方向 / 反向（转速反转）
			this->d_ang = target_ang - this->r_ang;
			int16_t over_cnt = (int)(this->d_ang/AGV_PI);
			this->vel = pow(-1, fabs(over_cnt))*this->vel;
			target_ang -= over_cnt*AGV_PI;
			if (target_ang - this->r_ang > AGV_PI/2)
			{
				target_ang -= AGV_PI;
				this->vel = -this->vel;
			}
			if (target_ang - this->r_ang < -AGV_PI/2)
			{
				target_ang += AGV_PI;
				this->vel = -this->vel;
			}
			this->ang = target_ang;

            // ====================================================================

            // 输出舵角
            float tmp_r_ang = this->ang;
            this->d_r_ang = tmp_r_ang - this->r_ang;
            this->r_ang = LIMIT(tmp_r_ang,this->r_ang-AGV_RUDDER_MOVE_D,this->r_ang+AGV_RUDDER_MOVE_D);
			if (fabs(r_ang-this->ang)<AGV_RUDDER_MIN_ERR)
			{
				rudder_ready = 1;
				if (vel_enable)
				{
					this->r_vel = LIMIT(this->vel, this->r_vel-AGV_SPD_MOV_D, this->r_vel+AGV_SPD_MOV_D);
				}
				else
				{
					this->r_vel = 0;
				}
			}
			else
			{
				rudder_ready = 0;
				this->r_vel = 0;
			}
            

            // 你原来的电机解算（完全不变）
            this->rud_m_spd = this->rud_m.status.speed;
            this->whe_m_spd = AGV_WHEEL_RATIO *(this->r_vel + AGV_RUD_WHEEL_RATIO*this->rud_m_spd);
            this->rud_m_ang = AGV_RUD_RATIO * this->r_ang * 180.0f / AGV_PI;

            this->whe_m.set_spd(this->whe_m_spd);
            this->rud_m.set_pos(this->rud_m_ang);
        }
        else if (rest_flag == 1)//缓启动模式，采用较小的舵和轮速变化率
        {
			float target_ang;
            if (fabsf(this->vel) > AGV_RUDDER_DEATHZOON_SPD)
			{
				target_ang = atan2(vy, vx) + this->ang_offset;
				// ===================== 【最短路径回正】 =====================
				this->d_ang = target_ang - this->r_ang;
			int16_t over_cnt = (int)(this->d_ang/AGV_PI);
			this->vel = pow(-1, fabs(over_cnt))*this->vel;
			target_ang -= over_cnt*AGV_PI;
			if (target_ang - this->r_ang > AGV_PI/2)
			{
				target_ang -= AGV_PI;
				this->vel = -this->vel;
			}
			if (target_ang - this->r_ang < -AGV_PI/2)
			{
				target_ang += AGV_PI;
				this->vel = -this->vel;
			}
			this->ang = target_ang;

            // ==========================================================
			}
			else
			{
				this->vel = 0;
				//target_ang = rest_ang + this->ang_offset;
			}

            

            float tmp_r_ang = this->ang;
            this->d_r_ang = tmp_r_ang - this->r_ang;
            this->r_ang = LIMIT(tmp_r_ang,this->r_ang-AGV_RUDDER_MOVE_SMOOTHD,this->r_ang+AGV_RUDDER_MOVE_SMOOTHD);
			if (fabs(r_ang-this->ang)<AGV_RUDDER_MIN_ERR)
			{
				
				if (vel_enable)
				{
					this->r_vel = LIMIT(this->vel, this->r_vel-AGV_SPD_MOV_SMOOTHD, this->r_vel+AGV_SPD_MOV_SMOOTHD);
					
				}
				else
				{
					this->r_vel = 0;
				}
				if (rudder_ready == 0)
				{
					if (fabsf(this->vel) > MAX(AGV_RUDDER_START_SPD, AGV_RUDDER_STOP_SPD))
					{
						this->rest_flag = 0;
					}
					else if(fabsf(this->vel) < AGV_RUDDER_DEATHZOON_SPD)
					{
						this->rest_cnt++;
					}
					else
					{
						if (this->rest_cnt > 0)
							this->rest_cnt--;
					}
					if (this->rest_cnt > AGV_REST_CNT)
					{
						rest_cnt = 0;
						//this->rest_flag = 2;
					}
				}
				rudder_ready = 1;
			}
			else
			{
				rudder_ready = 0;
				this->r_vel = 0;
			}

            this->rud_m_spd = this->rud_m.status.speed;
            this->whe_m_spd = AGV_WHEEL_RATIO *(10*this->r_vel + AGV_RUD_WHEEL_RATIO*this->rud_m_spd);
            this->rud_m_ang = AGV_RUD_RATIO * (this->r_ang * 180.0f / AGV_PI);

            this->whe_m.set_spd(this->whe_m_spd);
            this->rud_m.set_pos(this->rud_m_ang);
        }
		
    }
    else
    {
        if (this->whe_m.online_flag && this->rud_m.online_flag)
        {
			if (!H7_ctrBoard.deforceFlag)
			{
				if (start_cnt > 0xf0)
				{
					uint8_t hall_value = align_hall.value();

					if (this->align_start_flag)
					{
						if (this->set_zero_flag == 0)
							d_r_ang += 0.5f;

						this->rud_m.set_pos(d_r_ang);

						this->rud_m_spd = this->rud_m.status.speed;
						this->whe_m_spd = AGV_WHEEL_RATIO *(0 + AGV_RUD_WHEEL_RATIO*this->rud_m_spd);
						this->whe_m.set_spd(this->whe_m_spd);

						if (last_hall && !hall_value)
						{
							this->set_zero_flag = 1;
						}
						if (this->set_zero_wait_cnt == 500)
						{
							this->rud_m.set_orgin();
							this->align_flag = 1;
						}
						else if(this->set_zero_flag)
						{
							this->set_zero_wait_cnt++;
						}
						last_hall = hall_value;
					}
					else
					{
						this->align_start_flag = 1;
						//d_r_ang = rud_m.status.position;
					}
				}
				else
				{
					if (start_cnt == 0x0f)
					{
						this->rud_m.set_orgin();
					}
					else
					{
						this->rud_m.set_cur(0);
						this->whe_m.set_cur(0);
					}
					start_cnt++;
					
				}
			}
        }
        else if (!this->align_flag)
        {
			if (H7_ctrBoard.pw_voltage > 10 && sysTimer_getTimeS() - power_on_tim > 5)
			{
				H7_ctrBoard.force_reboot = 1;
			}

        }
    }
}
//void wheel_group::ctrl(float vx, float vy)
//{
//	align_hall.value();
//	this->wheel_spd_err = this->wheel_inner_pid.err;
//	this->rudder_spd_err = this->rudder_inner_pid.err;
//	this->rudder_ang_err = this->rudder_outer_pid.err;
//	if (this->align_flag)
//	{
//		this->target_vx = vx;
//		this->target_vy = vy;
//		
//		
//		this->vel = sqrt(vx*vx + vy*vy);
//		
//		if (this->vel != 0)
//		{
//			float tmp_ang = atan2(vy,vx) + this->ang_offset;
//			//steerWheelOpt(this->target_vx,this->target_vy,this->ang,&this->ang,&this->r_vel);
//			this->d_ang = tmp_ang - this->ang;
//			int16_t over_cnt = (int)(this->d_ang/AGV_PI);
//			this->vel = pow(-1, fabs(over_cnt))*this->vel;
//			tmp_ang -= over_cnt*AGV_PI;
////			do
////			{
////				this->d_ang = tmp_ang - this->ang;
////				if (d_ang > AGV_PI)
////				{
////					tmp_ang -= AGV_PI;
////					this->vel = -this->vel;
////				}
////				else if(d_ang < -AGV_PI)
////				{
////					tmp_ang += AGV_PI;
////					this->vel = -this->vel;
////				}
////				this->d_ang = tmp_ang - this->ang;
////			}while(fabsf(this->d_ang) >= AGV_PI);
//			this->ang = tmp_ang;
//			float tmp_r_ang = this->ang;
//			
//			
////			if ((fabsf(this->d_ang) >= AGV_PI*0.99f))
////			{
////				this->shift_flag = !this->shift_flag;
////			}
////			float tmp_r_ang;
////			if (this->shift_flag)
////			{
////				tmp_r_ang = this->ang + AGV_PI;
////				this->r_vel = -this->vel;
////			}
////			else
////			{
////				tmp_r_ang = this->ang;
////				this->r_vel = this->vel;
////			}
//			this->d_r_ang = tmp_r_ang - this->r_ang;
//			this->r_ang = tmp_r_ang;
//			this->r_vel = this->vel;
//			this->rud_m_spd = this->rud_m.status.speed;
//			this->whe_m_spd = AGV_WHEEL_RATIO *(this->r_vel + AGV_RUD_WHEEL_RATIO*this->rud_m_spd);
//			this->rud_m_ang = AGV_RUD_RATIO * this->r_ang *180/3.14;
//			
//			this->whe_m.set_spd(this->whe_m_spd);
//			this->rud_m.set_pos(this->rud_m_ang);
//		}
//		else
//		{
////			steerWheelOpt(1,0,this->ang,&this->ang,&this->r_vel);
//			float tmp_ang = 0 + this->ang_offset;
//			this->d_ang = tmp_ang - this->ang;
//			int16_t over_cnt = (int)(this->d_ang/AGV_PI);
//			this->vel = pow(-1, fabs(over_cnt));
//			tmp_ang -= over_cnt*AGV_PI;
////			do
////			{
////				this->d_ang = tmp_ang - this->ang;
////				if (d_ang > AGV_PI)
////				{
////					tmp_ang -= AGV_PI;
////					this->vel = -this->vel;
////				}
////				else if(d_ang < -AGV_PI)
////				{
////					tmp_ang += AGV_PI;
////					this->vel = -this->vel;
////				}
////				this->d_ang = tmp_ang - this->ang;
////			}while(fabsf(this->d_ang) >= AGV_PI);
//			this->ang = tmp_ang;
//			float tmp_r_ang = this->ang;
//			
//			this->d_r_ang = tmp_r_ang - this->r_ang;
//			this->r_ang = tmp_r_ang;
//			
//			this->rud_m_spd = this->rud_m.status.speed;
//			this->whe_m_spd = AGV_WHEEL_RATIO *(0 + AGV_RUD_WHEEL_RATIO*this->rud_m_spd);
//			this->rud_m_ang = AGV_RUD_RATIO * (this->r_ang*180/3.14);
//			
//			this->whe_m.set_spd(this->whe_m_spd);
//			this->rud_m.set_pos(this->rud_m_ang);
//		}
//	}
//	else
//	{
//		if (this->whe_m.online_flag && this->rud_m.online_flag && !H7_ctrBoard.deforceFlag)
//		{
//			uint8_t hall_value = align_hall.value();

//			if (this->align_start_flag)
//			{
//				if (this->set_zero_flag == 0)
//					d_r_ang += 0.5f;
//				
//				this->rud_m.set_pos(d_r_ang);
//	
//					
//				this->rud_m_spd = this->rud_m.status.speed;			
//				this->whe_m_spd = AGV_WHEEL_RATIO *(wspd + AGV_RUD_WHEEL_RATIO*this->rud_m_spd);		
//				this->whe_m.set_spd(this->whe_m_spd);
//				if (last_hall && !hall_value)
//				{
//					this->set_zero_flag = 1;
//					
//					
//				}
//				if (this->set_zero_wait_cnt == 500)
//				{
//					this->rud_m.cmd_set_orgin();
//					this->align_flag = 1;
//				}
//				else if(this->set_zero_flag)
//				{
//					this->set_zero_wait_cnt++;
//				}
//				last_hall = hall_value;
//			}
//			else
//			{
//				this->align_start_flag = 1;
//				d_r_ang = rud_m.status.position;
//			}

//		}
//		else
//		{

//		}
//	}
//}