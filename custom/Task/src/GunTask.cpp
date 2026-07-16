#include "GunTask.h"
#include "UAV_Gimbal_Task.h"

extern UAV_Gimbal gimbal;
uint32_t gun_task_buf[GUN_TASK_SIZE];

#if GUN_TASK_IF
gun uav_gun;
#endif




void GunTaskHandle(void const* argumrnt)
{
	while(1)
	{
#if GUN_TASK_IF
		uav_gun.fm_update();
		uav_gun.gun_update();
		osDelay(2);
#endif
	}
}

gun::gun() : RTOS_Task(GunTaskHandle, osPriorityNormal, GUN_TASK_SIZE, gun_task_buf), left_motor(brushless_motor(0)), right_motor(brushless_motor(1))
{     
	
	
	this->fm_pos.setBasePidArray(&this->pos_pid, 1);
	this->fm_pos.setFfValueArray(&this->pm_Ff, 1);
	this->fm_pos.setParamIndex(0,0,0,0);

	this->fm_motor.setAngleController(&fm_pos);
	this->fm_motor.setSpeedController(&fm_spd);
	this->gun_state_monitor.addGraphics(&this->spd_lable);
	this->gun_state_monitor.addGraphics(&this->differ_lable);
	this->gun_state_monitor.addGraphics(&this->freq_lable);
}


void gun::gun_update()
{
	
	if ((sysTimer_getTimeS() - rotor_on_tim > ROTOR_READY_TIM))
	{
		RotorState = on;
	}
	left_motor.ctrlThr(RotorState == on ? motor_spd + motor_differ:0);
	right_motor.ctrlThr(RotorState == on ? motor_spd - motor_differ:0);
//	vol_fac = NORMAL_VOL/H7_ctrBoard.pw_voltage;
//	if (gimbal.gim_file_str.gim_str.rotor_spd > 0)
//	{
//		motor_spd = gimbal.gim_file_str.gim_str.rotor_spd;
//		rotor_spd_spp_r.reset({0,0}, {motor_spd - ROTOR_DIFFER}, ROTOR_READY_TIM); 
//		rotor_spd_spp_l.reset({0,0}, {motor_spd + ROTOR_DIFFER}, ROTOR_READY_TIM);
//		rotor_stop_spp_r.reset({motor_spd - ROTOR_DIFFER}, {0,0}, ROTOR_OFF_TIM);
//		rotor_stop_spp_l.reset({motor_spd + ROTOR_DIFFER}, {0,0}, ROTOR_OFF_TIM);
//	}
//	static uint8_t first_blt_ctrl = 1;
//	
//	if (this->bullet_spd != (float)gimbal.judg_data_1.bullet_spd)
//	{
//		if (first_blt_ctrl == 0)
//		{
//			
//				
//			this->bullet_spd = (float)gimbal.judg_data_1.bullet_spd;
//			if (this->bullet_spd > MIN_ACCEPTABLE_BLT_SPD)
//			{
//				if (this->bullet_spd < MIN_BLT_SPD)
//				{
//					motor_spd += this->bullet_ctrl_kp*(NORMAL_BLT_SPD - bullet_spd);
//				}
//				if (this->bullet_spd > MAX_BLT_SPD)
//				{
//					motor_spd += this->bullet_ctrl_kp*(NORMAL_BLT_SPD - bullet_spd);
//				}
//				LIMIT_MIN_MAX(motor_spd, MIN_ROTOR_SPD, MAX_ROTOR_SPD);
//			}
//			
//			gimbal.gim_file_str.gim_str.rotor_spd = motor_spd;
//		}
//		else
//		{
//			
//			first_blt_ctrl = 0;
//		}
//		
//		
//	}
//	else
//	{
//		this->bullet_spd = (float)gimbal.judg_data_1.bullet_spd;
//	}
//	
//	
//	//�������
//	if (RotorState == on && (sysTimer_getTimeS() - rotor_on_tim > ROTOR_READY_TIM))
//	{
//		static float last_ch11 = 0;
//		if (board_rc.remoter.rc.ch[11] > 400 || board_rc.remoter.left_jump)
//		{
//			if (board_rc.remoter.dbus_joy.SW1 == RC::Down)
//			{
//				if (board_vision.vis_recv_dat.vision_recv_struct.beat)
//				{
//					FIRE;
//				}
//				else
//				{
//					CEASE_FIRE;
//				}
//			}
//			else if (board_vision.vis_recv_dat.vision_recv_struct.objID == 8 && gimbal.gim_sta == vision_ctrl)
//			{
//				BASE_FIRE;
////				static float lst_start_fire_tim = 0;
////				if (sysTimer_getTimeS() - lst_start_fire_tim > BASE_SHOOT_TIM + BASE_RST_TIM)
////				{
////					lst_start_fire_tim = sysTimer_getTimeS();
////				}
////				if (sysTimer_getTimeS() - lst_start_fire_tim < BASE_SHOOT_TIM)
////				{
////					FIRE;
////				}
////				else
////				{
////					CEASE_FIRE;
////				}
//			}
//			else if (gimbal.check_flag)
//			{
//				CHECK_FIRE;
//			}
//			else 
//			{
//				FIRE;
//			}
//		}
//		else if (gimbal.gim_sta == vision_ctrl && board_vision.vis_recv_dat.vision_recv_struct.objID != 8)
//		{
////			static uint8_t last_beat = 0;
////			if(board_vision.vis_recv_dat.vision_recv_struct.beat && last_beat == 0)
////				one_bullet_flag = 1;
////			
////			last_beat = board_vision.vis_recv_dat.vision_recv_struct.beat;
//			if (board_vision.vis_recv_dat.vision_recv_struct.beat)
//				FIRE;
//		}
//		else
//		{
//			CEASE_FIRE;
//		}
//		
//		
//		if (last_ch11 > -400 && board_rc.remoter.rc.ch[11] < -400)
//		{
//			
//			one_bullet_flag = 1;
//		}
//		last_ch11 = board_rc.remoter.rc.ch[11];
//	}
////	RotorState = on;
////	if (sysTimer_getTimeS() > 5)
////		debug_flag = 1;
//	
//	
//	if ((board_rc.remoter.sbus_joy.SWB == RC::Up  || board_rc.remoter.dbus_joy.SW2 == RC::Up || debug_flag))
//	{
//		if (RotorState == off)
//		{
//			rotor_on_tim = sysTimer_getTimeS();
//			//one_bullet_flag = 1;
//		}
//		RotorState = on;
//	}
//	else
//	{
//		if (RotorState == on)
//		{
//			rotor_off_tim = sysTimer_getTimeS();
//		}
//		RotorState = off;
////		motor_spd += board_rc.remoter.main_channels.thr*0.000001*sen;
////		motor_differ += board_rc.remoter.main_channels.rud*0.000001*sen;
//	}
//	left_motor.ctrlThr(RotorState == on ? vol_fac*this->rotor_spd_spp_l.now_state(sysTimer_getTimeS() - rotor_on_tim).x:vol_fac*this->rotor_stop_spp_l.now_state(sysTimer_getTimeS() - rotor_off_tim).x);
//	right_motor.ctrlThr(RotorState == on ?vol_fac*this->rotor_spd_spp_r.now_state(sysTimer_getTimeS() - rotor_on_tim).x:vol_fac*this->rotor_stop_spp_r.now_state(sysTimer_getTimeS() - rotor_off_tim).x);
////	left_motor.ctrlThr(RotorState == on ? motor_spd + motor_differ:0);
////	right_motor.ctrlThr(RotorState == on ? motor_spd - motor_differ:0);
}
void gun::fm_update()
{
	this->fm_lock_check();
	this->fm_lock_handle();
	this->excutePos();
	circle_time+=RUN_CIRCLE_TIME;
}

void gun::fm_lock_check()
{
//	if (fabsf(fm_motor.canInfo.total_angle_f - current_position) > LOCK_JUDG_POSITION_DIFFER)
//	{
//		LockFlag = lock;
//	}
	if (fm_motor.onlineFlag && ABS(fm_motor.canInfo.speed_rpm) < FM_LOCK_MIN_SPD && ABS(fm_motor.canInfo.trueCurrent) > FM_LOCK_MAX_CUR)
	{
		
		if (this->lock_time > FM_LOCK_JUDG_TIM)
		{
			LockFlag = lock;
			this->lock_time = FM_LOCK_JUDG_TIM + FM_UNLOCK_JUDG_TIM;
		}
		else
		{
		
			this->lock_time++;
		}
		
	}
	else
	{
		if (this->lock_time >= 0)
		{
			this->lock_time--;
		}
		if (this->lock_time < FM_LOCK_JUDG_TIM)
		{
			LockFlag = unlock;
			//this->lock_time = 0;
		}
		
		
	}
}

void gun::fm_lock_handle()
{
	static uint32_t N_DirectionStartTime = 0;
	if (LockFlag == lock)
	{
		
		if (N_DirectionStartTime == 0)
		{
			current_position = fm_motor.canInfo.total_angle_f;
			N_DirectionStartTime = circle_time;
			m_direction = N;
		}
		N_DirectionStartTime++;
		//if (circle_time - N_DirectionStartTime > LOCK_DISSMISS_TIME/RUN_CIRCLE_TIME)
//		if (circle_time - N_DirectionStartTime > LOCK_DISSMISS_TIME * RUN_CIRCLE_TIME)
//		{
//			current_position = fm_motor.canInfo.total_angle_f;
//			N_DirectionStartTime = 0;
//			LockFlag = unlock;
//			m_direction = P;
//		}
		

	}
	else
	{
		if (m_direction == N)
		{
			current_position = fm_motor.canInfo.total_angle_f;
			N_DirectionStartTime = 0;
			m_direction = P;
		}
	}
}

void gun::excutePos()
{
	fm_freq = (LockFlag==lock)?10:fm_freq;
	this->pm_Ff = (float)main_dir*fm_freq * (float)ONE_BULLET_POSITION;
	unitD_pos = (fm_freq * (float)ONE_BULLET_POSITION) * ((float)RUN_CIRCLE_TIME/1000);
	if ((RotorState == on && (sysTimer_getTimeS() - rotor_on_tim > ROTOR_READY_TIM)) && H7_ctrBoard.deforceFlag == 0 && fm_motor.onlineFlag && (fm_freq > 0.1f || one_bullet_flag))
	{
		
		if (one_bullet_flag)
		{
			if (one_bullet_flag == 1)
			{
				current_position += (float)main_dir*ONE_BULLET_POSITION;
				one_bullet_flag++;
			}
			else if (fabsf(this->fm_pos.err) < FM_MIN_ERR)
			{
				one_bullet_flag = 0;
			}
		}
		else
		{
			current_position += (float)main_dir*(float)m_direction*unitD_pos;
		}
		

	}
	else
	{
		current_position = fm_motor.canInfo.total_angle_f;
		this->pm_Ff = 0;
	}
	fm_motor.setPosition(current_position);
	//this->pm_Ff = 0;
	
}

