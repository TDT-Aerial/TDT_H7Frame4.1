#include "UAV_QuadX.h"


#if UAV_QUAD_IF
UAV_QuadX uav = UAV_QuadX();
#endif

void UAV_TaskEntry(const void* arguments)
{
#if UAV_QUAD_IF
	uav.UAV_Start();
	
    while (1)
    {
		uav.taskSuspend();
        while (uav.UAV_Mod == init)
        {
            /* code */
			
            uav.UAV_Init();
            osDelay(1);
        }
        while (uav.UAV_Mod == motor_cali)
        {
			
            uav.UAV_MotorCali();
            osDelay(1);
        }
        while (uav.UAV_Mod == stab)
        {
			
			uav.UAV_Observer();
			uav.UAV_RemoterRecv();
			uav.UAV_Ang_Ctrl();
			uav.UAV_V_Ang_Ctrl();
			
			uav.uav_local_position_target.ang.x = -uav.remoter.ele*0.3;
			uav.uav_local_position_target.ang.y = uav.remoter.ail*0.3;
			if (H7_ctrBoard.deforceFlag == 0)
			{
				uav.uav_local_position_target.ang.z -= uav.remoter.rub*0.001f;
			}
			else
			{
				uav.uav_local_position_target.ang.z = uav.uav_local_position.ang.z;
			}
			
			uav.UAV_CtrlCalc(uav.v_roll_ctrl.result,uav.v_pit_ctrl.result,uav.v_yaw_ctrl.result,uav.remoter.thr);
			uav.UAV_Output();
			osDelay(1);
        }
		while (uav.UAV_Mod == alt)
        {
			
			
			uav.uav_local_position_target.ang.x = -uav.remoter.ele*0.3;
			uav.uav_local_position_target.ang.y = uav.remoter.ail*0.3;
			if (H7_ctrBoard.deforceFlag == 0)
			{
				uav.uav_local_position_target.ang.z -= uav.remoter.rub*0.001f;
				uav.uav_local_position_target.pos.z += uav.remoter.thr*0.000001f;
			}
			else
			{
				uav.uav_local_position_target.ang.z = uav.uav_local_position.ang.z;
				uav.uav_local_position_target.pos.z = uav.uav_local_position.pos.z;
			}
			uav.UAV_Observer();
			uav.UAV_RemoterRecv();
			uav.UAV_Ang_Ctrl();
			uav.UAV_V_Ang_Ctrl();
			uav.UAV_Hgt_Ctrl();
			
			
			uav.UAV_CtrlCalc(uav.v_roll_ctrl.result,uav.v_pit_ctrl.result,uav.v_yaw_ctrl.result,uav.z_ctrl.result);
			uav.UAV_Output();
			osDelay(1);
        }
		while (uav.UAV_Mod == pos)
        {
			
			
			uav.UAV_RemoterRecv();
			uav.UAV_Output();
			osDelay(1);
        }
		

        
    }
#else
	while (1)
	{
		osDelay(1000);
	}
	
#endif    
}

void UAV_QuadX::UAV_Init()
{
	pit_pid.kp = 0.1;
	pit_pid.ki = 0;
	pit_pid.kd = 0.00095f;
	pit_pid.integralErrorMax = 0;
	pit_pid.resultMax = 5;
	
	v_pit_pid.kp = 2;
	v_pit_pid.ki = 0;
	v_pit_pid.kd = 0;
	v_pit_pid.integralErrorMax = 0;
	v_pit_pid.resultMax = 100;
	
	roll_pid.kp = 0.1;
	roll_pid.ki = 0;
	roll_pid.kd = 0.00095f;
	roll_pid.integralErrorMax = 0;
	roll_pid.resultMax = 5;
	
	v_roll_pid.kp = 2;
	v_roll_pid.ki = 0;
	v_roll_pid.kd = 0;
	v_roll_pid.integralErrorMax = 0;
	v_roll_pid.resultMax = 100;
	
	yaw_pid.kp = 0.1;
	yaw_pid.ki = 0;
	yaw_pid.kd = 0;
	yaw_pid.integralErrorMax = 0;
	yaw_pid.resultMax = 5;
	
	v_yaw_pid.kp = 2.5;
	v_yaw_pid.ki = 0;
	v_yaw_pid.kd = 0;
	v_yaw_pid.integralErrorMax = 0;
	v_yaw_pid.resultMax = 100;
	
	z_pid.kp = 10;
	z_pid.ki = 300000;
	z_pid.kd = 0.05f;
	z_pid.integralErrorMax = 0.0001f;
	z_pid.resultMax = 100;

	pit_ctrl.setPlanNum(1);
	pit_ctrl.fbValuePtr[0] = &this->uav_local_position.ang.x;
	pit_ctrl.paramPtr = &this->pit_pid;

	v_pit_ctrl.setPlanNum(1);
	v_pit_ctrl.fbValuePtr[0] = &this->uav_local_position.vel_ang.x;
	v_pit_ctrl.paramPtr = &this->v_pit_pid;

	roll_ctrl.setPlanNum(1);
	roll_ctrl.fbValuePtr[0] = &this->uav_local_position.ang.y;
	roll_ctrl.paramPtr = &this->roll_pid;

	v_roll_ctrl.setPlanNum(1);
	v_roll_ctrl.fbValuePtr[0] = &this->uav_local_position.vel_ang.y;
	v_roll_ctrl.paramPtr = &this->v_roll_pid;

	yaw_ctrl.setPlanNum(1);
	yaw_ctrl.fbValuePtr[0] = &this->uav_local_position.ang.z;
	yaw_ctrl.paramPtr = &this->yaw_pid;

	v_yaw_ctrl.setPlanNum(1);
	v_yaw_ctrl.fbValuePtr[0] = &this->uav_local_position.vel_ang.z;
	v_yaw_ctrl.paramPtr = &this->v_yaw_pid;
	
	z_ctrl.setPlanNum(1);
	z_ctrl.fbValuePtr[0] = &this->uav_local_position.pos.z;
	z_ctrl.paramPtr = &this->z_pid;

	this->UAV_Mod = alt;
}
void UAV_QuadX::UAV_Observer()
{
	this->uav_local_position.ang.x = board_imu.attitude_data.imuAngle[2];
	this->uav_local_position.ang.y = board_imu.attitude_data.imuAngle[1];
	this->uav_local_position.ang.z = board_imu.attitude_data.imuAngle[0];
	
	this->uav_local_position.vel_ang.x = board_imu.attitude_data.gyro[0];
	this->uav_local_position.vel_ang.y = board_imu.attitude_data.gyro[1];
	this->uav_local_position.vel_ang.z = board_imu.attitude_data.gyro[2];
#if MICO_FLOW_IF	
	this->uav_local_position.pos.x = board_flow.flow_dat.x;
	this->uav_local_position.pos.y = board_flow.flow_dat.y;
	this->uav_local_position.pos.z = board_flow.flow_dat.z;
#endif
}
void UAV_QuadX::UAV_Start()
{
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
}
void UAV_QuadX::UAV_MotorCali()
{
    static uint32_t motor_cali_tim = 0;
    static uint32_t thr_ = 0;
    if (motor_cali_tim == 0)
    {
        thr_ = HIGH_THR;
    }
    if (motor_cali_tim == 4000)
    {
        thr_ = LOW_THR - 49;        
    }
    if (motor_cali_tim == 8000)
    {
        thr_ = LOW_THR;
    }
    if (motor_cali_tim == 9000)
    {
        this->UAV_Mod = init;
    }
    TIM2->CCR1 = thr_;
    TIM2->CCR3 = thr_;
    TIM1->CCR1 = thr_;
    TIM1->CCR3 = thr_;
    motor_cali_tim++;
}
void UAV_QuadX::UAV_CtrlCalc(float u_r, float u_p, float u_y,float u_z)
{
	
	motor_output[0] = LIMIT(-u_r + u_p - u_y + u_z, 0, 100);
	motor_output[1] = LIMIT(-u_r - u_p + u_y + u_z, 0, 100);
	motor_output[2] = LIMIT( u_r - u_p - u_y + u_z, 0, 100);
	motor_output[3] = LIMIT( u_r + u_p + u_y + u_z, 0, 100);

}
void UAV_QuadX::UAV_Output()
{
	if (H7_ctrBoard.deforceFlag == 0)
	{
		TIM1->CCR1 = (uint32_t)motor_output[0]*(HIGH_THR - LOW_THR)/100 + LOW_THR;
		TIM1->CCR3 = (uint32_t)motor_output[1]*(HIGH_THR - LOW_THR)/100 + LOW_THR;
		TIM2->CCR1 = (uint32_t)motor_output[2]*(HIGH_THR - LOW_THR)/100 + LOW_THR;
		TIM2->CCR3 = (uint32_t)motor_output[3]*(HIGH_THR - LOW_THR)/100 + LOW_THR;
		
	}
	else
	{
		TIM2->CCR1 = LOW_THR;
		TIM2->CCR3 = LOW_THR;
		TIM1->CCR1 = LOW_THR;
		TIM1->CCR3 = LOW_THR;
	}
}

void UAV_QuadX::UAV_V_Ang_Ctrl()
{
	this->v_pit_ctrl.Calculate(this->uav_local_position_target.vel_ang.x);
	this->v_roll_ctrl.Calculate(this->uav_local_position_target.vel_ang.y);
	this->v_yaw_ctrl.Calculate(this->uav_local_position_target.vel_ang.z);
}

void UAV_QuadX::UAV_Hgt_Ctrl()
{
	this->z_ctrl.Calculate(this->uav_local_position_target.pos.z);
}
void UAV_QuadX::UAV_Ang_Ctrl()
{
	this->pit_ctrl.Calculate(this->uav_local_position_target.ang.x);
	this->roll_ctrl.Calculate(this->uav_local_position_target.ang.y);
	this->yaw_ctrl.Calculate(this->uav_local_position_target.ang.z);
	this->uav_local_position_target.vel_ang.x = pit_ctrl.result;
	this->uav_local_position_target.vel_ang.y = roll_ctrl.result;
	this->uav_local_position_target.vel_ang.z = yaw_ctrl.result;
}

void UAV_QuadX::UAV_RemoterRecv()
{
    this->remoter.ail = ((float)board_rc.remoter.rc.ch[UAV_AIL_CH] - 1024)*100/660;
	this->remoter.ele = ((float)board_rc.remoter.rc.ch[UAV_ELE_CH] - 1024)*100/660;
	this->remoter.thr = ((float)board_rc.remoter.rc.ch[UAV_THR_CH] - 1024)*100/660;
	this->remoter.rub = ((float)board_rc.remoter.rc.ch[UAV_RUB_CH] - 1024)*100/660;
	
	
	switch (board_rc.remoter.sbus_joy.SWB)
	{
		case RC::Down:
			this->UAV_Mod = stab;
			break;
		case RC::Mid:
			this->UAV_Mod = alt;
			break;
		case RC::Up:
			this->UAV_Mod = pos;
			break;
	}
	
	
}