#include "Chassis_task.h"
#include "sbus.h"
#include "Board_IMU_Task.h"



#if UAV_CHASSIS_IF
Chassis uav_chassis = Chassis();
#endif
uint32_t Chassis_Task_Buff[CHASSIS_TASK_SIZE];

#define CATCHER_ID 3
#define CARRYER_ID 2
#define GIMBAL_ID 1
float ang_test[4] = {180,180,0,150};
void ChassisTask(const void *argument)
{
#if UAV_CHASSIS_IF
	
	
	uav_chassis.Init();
	uav_chassis.target_yaw = board_imu.altitude_data.yaw_overRound;
    while (1)
    {
		if (H7_ctrBoard.deforceFlag)
		{
			uav_chassis.target_yaw = board_imu.altitude_data.yaw_overRound;
			
			
			static RC::SWPos last_swb_pos = board_rc.remoter.sbus_joy.SWB;
			if (last_swb_pos == RC::Down && board_rc.remoter.sbus_joy.SWB == RC::Up)
			{
				uav_chassis.get_hgt.write((uint8_t*)&uav_chassis.lift_position,4);
				uav_chassis.get_height = uav_chassis.lift_position;
			}
			last_swb_pos = board_rc.remoter.sbus_joy.SWB;
			
		}
		else
		{
			if (fabsf((float)board_rc.remoter.rc.ch[UAV_RUB_CH] - 1024) > 3)
			{
				uav_chassis.target_yaw -= ((float)board_rc.remoter.rc.ch[UAV_RUB_CH] - 1024)*180/(125000*3.14);
			}
		}
		
		static RC::SWPos last_swc_pos = board_rc.remoter.sbus_joy.SWC;

		
		if (last_swc_pos == RC::Mid && board_rc.remoter.sbus_joy.SWC == RC::Up)
		{
			if (uav_chassis.lift_mod == idel)
				uav_chassis.lift_mod = get;
		}
		if (last_swc_pos == RC::Mid && board_rc.remoter.sbus_joy.SWC == RC::Down)
		{
			if (uav_chassis.lift_mod == idel)
				uav_chassis.lift_mod = put;
		}
		last_swc_pos = board_rc.remoter.sbus_joy.SWC;
		
		if (uav_chassis.lift_mod == get)
		{
			
			uav_chassis.lift_get();
		}
		if (uav_chassis.lift_mod == put)
		{
			
			uav_chassis.lift_put();
		}
		
		uav_chassis.lift_target += ((float)board_rc.remoter.rc.ch[UAV_THR_CH] - 1024)/12;
		uav_chassis.yaw_ctrl.Calculate(uav_chassis.target_yaw);
		uav_chassis.Observer();
////        uav_chassis.chassis_spd(((float)board_rc.remoter.rc.ch[UAV_AIL_CH] - 1024)*16,
////                                ((float)board_rc.remoter.rc.ch[UAV_ELE_CH] - 1024)*16,
////                                -((float)board_rc.remoter.rc.ch[UAV_RUB_CH] - 1024)*15);
//		
//		float v_x = -((float)board_rc.remoter.rc.ch[UAV_AIL_CH] - 1024)*sinf(board_imu.altitude_data.imuAngle[INS_YAW_ADDRESS_OFFSET]*3.14/180) + 
//					((float)board_rc.remoter.rc.ch[UAV_ELE_CH] - 1024)*cosf(board_imu.altitude_data.imuAngle[INS_YAW_ADDRESS_OFFSET]*3.14/180);
//		
//		
//		float v_y = ((float)board_rc.remoter.rc.ch[UAV_AIL_CH] - 1024)*cosf(board_imu.altitude_data.imuAngle[INS_YAW_ADDRESS_OFFSET]*3.14/180) + 
//					((float)board_rc.remoter.rc.ch[UAV_ELE_CH] - 1024)*sinf(board_imu.altitude_data.imuAngle[INS_YAW_ADDRESS_OFFSET]*3.14/180);
		uav_chassis.chassis_spd(((float)board_rc.remoter.rc.ch[UAV_AIL_CH] - 1024)/10,
							((float)board_rc.remoter.rc.ch[UAV_ELE_CH] - 1024)/10,
							uav_chassis.yaw_ctrl.result );
//		uav_chassis.chassis_spd(v_y/10,  
//							v_x/10,
//							uav_chassis.yaw_ctrl.result );
		
							
		
        uav_chassis.motor_update();
        osDelay(2);
    }
#endif
}
Chassis::Chassis() : RTOS_Task(ChassisTask, osPriorityHigh, CHASSIS_TASK_SIZE, Chassis_Task_Buff)
{
    // load pid to the motors
    this->motor_inner.kp = 5;
    this->motor_inner.ki = 1000;
    this->motor_inner.kd = 0;
    this->motor_inner.integralErrorMax = 0.01f;
    this->motor_inner.resultMax = Motor::getMotorCurrentLimit(M2006)/3;
	
	

    this->motor_outer.kp = 2;
    this->motor_outer.ki = 0;
    this->motor_outer.kd = 0;
    this->motor_outer.integralErrorMax = 0;
    this->motor_outer.resultMax = Motor::getMotorSpeedLimit(M2006);
	
	this->lift_motor_inner.kp = 5;
    this->lift_motor_inner.ki = 0;
    this->lift_motor_inner.kd = 0;
    this->lift_motor_inner.integralErrorMax = 0.01f;
    this->lift_motor_inner.resultMax = Motor::getMotorCurrentLimit(M2006)/3;
	
	

    this->lift_motor_outer.kp = 5;
    this->lift_motor_outer.ki = 5000;
    this->lift_motor_outer.kd = 0.5;
    this->lift_motor_outer.integralErrorMax = 0.01;
    this->lift_motor_outer.resultMax = Motor::getMotorSpeedLimit(M2006);

	
	this->yaw_pid.kp = 1;
	this->yaw_pid.ki = 100;
	this->yaw_pid.kd = 0;
	this->yaw_pid.integralErrorMax = 0.01f;
	this->yaw_pid.resultMax =  60000;
	
	this->yaw_ctrl.paramPtr = &this->yaw_pid;
	this->yaw_ctrl.setPlanNum(1);
	this->yaw_ctrl.fbValuePtr[0] = &this->calc_pos_ENU.z;
	
    
}

void Chassis::lift_put()
{
	static uint16_t t = 0;
	static uint8_t now_wait_tim;
	static uint8_t state = 0;
	if (this->lift_get_num == 0)
	{
		this->lift_mod = idel;
		return;
	}
	if (state == 0)
	{
		if (t == 0)
		{
			now_wait_tim = MAX(setServoAng(CATCHER_ID, CATCHER_LET_GO_ANG), setServoAng(GIMBAL_ID, LIFT_YAW_PUT))  + 500;
		}
		t++;
		if (t >= now_wait_tim)
		{
			t = 0;
			state++;
		}
		
	}
	else if (state == 1)
	{
		setServoAng(CARRYER_ID, this->carryer_ang[this->lift_get_num - 1]);
		this->lift_target = LIFT_PUT_POS;
		t++;
		if (t >= 10)
		{
			if (fabsf(this->lift_motor.pidOuter.error) < LIFT_ACCE_ERR || t >= MAX_WAIT_TIM)
			{
				t = 0;
				state ++;
			}
		}
	}
	if (state == 2)
	{
		if (t == 0)
		{
			now_wait_tim = setServoAng(CATCHER_ID, CATCHER_CATCH_ANG);
			
			
		}
		t++;
		if (t >= now_wait_tim)
		{
			t = 0;
			state++;
		}
		
	}
	else if (state == 3)
	{
		this->lift_target = LIFT_MAX_POS;
		t++;
		if (t >= 10)
		{
			if (fabsf(this->lift_motor.pidOuter.error) < LIFT_ACCE_ERR || t >= MAX_WAIT_TIM)
			{
				t = 0;
				state ++;
			}
		}
	}
	if (state == 4)
	{
		if (t == 0)
		{
			now_wait_tim = setServoAng(GIMBAL_ID, LIFT_YAW_GET);
			
		}
		t++;
		if (t >= now_wait_tim)
		{
			t = 0;
			state++;
		}	
	}
	else if (state == 5)
	{
//		if (board_rc.remoter.sbus_joy.SWD == RC::Down)
//		{
//			this->lift_target = LIFT_GET_POS;
//		}
//		else
//		{
			this->lift_target = this->put_pos[lift_get_num-1];
//		}
		t++;
		if (t >= 10)
		{
			if (fabsf(this->lift_motor.pidOuter.error) < LIFT_ACCE_ERR || t >= MAX_WAIT_TIM)
			{
				t = 0;
				state ++;
			}
		}
	}
	if (state == 6)
	{
		if (t == 0)
		{
			now_wait_tim = setServoAng(CATCHER_ID, CATCHER_LET_GO_ANG);
					
		}
		t++;
		if (t >= now_wait_tim)
		{
			t = 0;
			state++;
		}
		
	}
	else if (state == 7)
	{
		this->lift_target = LIFT_MAX_POS;
		t++;
		if (t >= 10)
		{
			if (fabsf(this->lift_motor.pidOuter.error) < LIFT_ACCE_ERR || t >= MAX_WAIT_TIM)
			{
				
				t = 0;
				state = 0;
				this->lift_mod = idel;
				this->lift_get_num --;
//				if (this->lift_get_num == 0)
//				{
//					this->lift_put_num = 3;
//				}
			}
		}
	}
	
}

void Chassis::lift_get()
{
	static uint16_t t = 0;
	static uint8_t now_wait_tim;
	static uint8_t state = 0;
	
	if (this->lift_get_num == 3)
	{
		this->lift_mod = idel;
		return;
	}
	if (state == 0)
	{
		if (t == 0)
		{
			now_wait_tim = MAX(setServoAng(CATCHER_ID, CATCHER_LET_GO_ANG), setServoAng(GIMBAL_ID, LIFT_YAW_GET));
		}
		t++;
		if (t >= now_wait_tim)
		{
			t = 0;
			state++;
		}
		
	}
	else if (state == 1)
	{
		setServoAng(CARRYER_ID, this->carryer_ang[this->lift_get_num]);
		//this->lift_target = LIFT_GET_POS;
		this->lift_target = this->get_height;
		t++;
		if (t >= 10)
		{
			if (fabsf(this->lift_motor.pidOuter.error) < LIFT_ACCE_ERR || t >= MAX_WAIT_TIM)
			{
				t = 0;
				state ++;
			}
		}
	}
	if (state == 2)
	{
		if (t == 0)
		{
			now_wait_tim = setServoAng(CATCHER_ID, CATCHER_CATCH_ANG);
			
			
		}
		t++;
		if (t >= now_wait_tim)
		{
			t = 0;
			state++;
		}
		
	}
	else if (state == 3)
	{
		this->lift_target = LIFT_MAX_POS;
		t++;
		if (t >= 10)
		{
			if (fabsf(this->lift_motor.pidOuter.error) < LIFT_ACCE_ERR || t >= MAX_WAIT_TIM)
			{
				t = 0;
				state ++;
			}
		}
	}
	if (state == 4)
	{
		if (t == 0)
		{
			now_wait_tim = setServoAng(GIMBAL_ID, LIFT_YAW_PUT);
			
		}
		t++;
		if (t >= now_wait_tim)
		{
			t = 0;
			state++;
		}	
	}
	else if (state == 5)
	{
		this->lift_target = LIFT_PUT_POS;
		t++;
		if (t >= 10)
		{
			if (fabsf(this->lift_motor.pidOuter.error) < LIFT_ACCE_ERR || t >= MAX_WAIT_TIM)
			{
				t = 0;
				state ++;
			}
		}
	}
	if (state == 6)
	{
		if (t == 0)
		{
			now_wait_tim = setServoAng(CATCHER_ID, CATCHER_LET_GO_ANG);
					
		}
		t++;
		if (t >= now_wait_tim)
		{
			t = 0;
			state++;
		}
		
	}
	else if (state == 7)
	{
		this->lift_target = LIFT_MAX_POS;
		t++;
		if (t >= 10)
		{
			if (fabsf(this->lift_motor.pidOuter.error) < LIFT_ACCE_ERR || t >= MAX_WAIT_TIM)
			{
				t = 0;
				state ++;
			}
		}
	}
	if (state == 8)
	{
		if (t == 0)
		{
			now_wait_tim = MAX(setServoAng(CATCHER_ID, CATCHER_LET_GO_ANG), setServoAng(GIMBAL_ID, LIFT_YAW_GET));
		}
		t++;
		if (t >= now_wait_tim)
		{
			t = 0;
			state = 0;
			this->lift_mod = idel;
			this->lift_get_num ++;
			
		}
		
	}
}

float Chassis::setServoAng(uint8_t id, float ang)
{
	int16_t tmp = ang*2000/180 + 500;
	float tim = fabsf(ang - this->getServoAng(id))*SERVO_ANG_TIM_FACTOR;
	this->servo_ang[id - 1] = ang;
	
	switch (id)
	{
		case 1:
			TIM1->CCR3 = tmp;
			break;
		case 2:
			TIM1->CCR1 = tmp;
			break;
		case 3:
			TIM2->CCR3 = tmp;
			break;
		case 4:
			TIM2->CCR1 = tmp;
			break;
	}
	return 1000;
	
}

float Chassis::getServoAng(uint8_t id)
{
	return this->servo_ang[id - 1];
}
void Chassis::lift_cali()
{
	if (H7_ctrBoard.deforceFlag == 0 )
	{
		this->lift_target -= 10;
		if (fabsf(this->lift_motor.pidOuter.error) >= 1000)
		{
			lift_cali_ok = 1;
			this->lift_motor_zero = this->lift_motor.canInfo.totalAngle_f;
			this->lift_target = 10000;
		}
	}
}
void Chassis::Init()
{
	//pwm
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
	
	this->setServoAng(GIMBAL_ID, LIFT_YAW_GET);
	//this->setServoAng(CARRYER_ID , this->carryer_ang[0]);
	this->setServoAng(CARRYER_ID , 0);
	this->setServoAng(CATCHER_ID, CATCHER_LET_GO_ANG);
	osDelay(500);	//等待舵机转到角度
	
	for (uint8_t i = 0; i < 4; i++)
    {
        //this->chassis_motor[i] = new Motor(M2006, &hfdcan1, 0x201 + i);
        this->chassis_motor[i].pidInner.paramPtr = &motor_inner;
        this->chassis_motor[i].pidInner.fbValuePtr[0] = &this->chassis_motor[i].canInfo.speed;

        this->chassis_motor[i].pidOuter.paramPtr = &motor_outer;
        this->chassis_motor[i].pidOuter.fbValuePtr[0] = &this->chassis_motor[i].canInfo.totalAngle_f;
    }
	
	
	this->lift_motor.pidInner.paramPtr = &lift_motor_inner;
	this->lift_motor.pidInner.fbValuePtr[0] = &this->lift_motor.canInfo.speed;
	this->lift_motor.pidOuter.paramPtr = &lift_motor_outer;
	this->lift_motor.pidOuter.fbValuePtr[0] = &this->lift_position;
	
	osDelay(10);
	this->lift_target = this->lift_motor.canInfo.totalAngle_f;
	while (lift_cali_ok == 0)
	{
		this->Observer();
		this->lift_cali();
		lift_motor.ctrlPosition(this->lift_target);
		osDelay(2);
		
	}
	this->get_hgt.read((uint8_t*)&this->get_height, 4);
	//while (this->get_hgt.file_busy());
}
void Chassis::Observer()
{
	this->real_spd.z = board_imu.altitude_data.gyro[INS_YAW_ADDRESS_OFFSET];
	this->calc_pos_ENU.z = board_imu.altitude_data.yaw_overRound;
	this->lift_position = this->lift_motor.canInfo.totalAngle_f - this->lift_motor_zero;
}

uint16_t ch4_out = 1049;
void Chassis::motor_update()
{
	TIM2->CCR1 = ch4_out;
	lift_motor.ctrlPosition(this->lift_target);
    if (chassisMod == stop || chassisMod == angle)
    {
        for (uint8_t i = 0; i < 4; i++)
        {
            //this->chassis_motor[i].ctrlPosition(this->motor_angle[i]);
			this->chassis_motor[i].ctrlSpeed(this->motor_spd_rpm[i]);
			//this->chassis_motor[i].ctrlSpeed(wheels_spd[i]);
        }
    }
    else if (chassisMod == spd)
    {
        for (uint8_t i = 0; i < 4; i++)
        {
            this->chassis_motor[i].ctrlSpeed(this->motor_spd_rpm[i]);
			//this->chassis_motor[i].ctrlSpeed(wheels_spd[i]);
        }
    }
}

void Chassis::chassis_spd(float x, float y, float z)
{
    chassisMod = spd;
    this->wheels_spd[0] = -(-x + y + z * (CHASSIS_RX + CHASSIS_RY));
    this->wheels_spd[1] = -(x + y + z * (CHASSIS_RX + CHASSIS_RY));
    this->wheels_spd[2] = (-x + y - z * (CHASSIS_RX + CHASSIS_RY));
    this->wheels_spd[3] = (x + y - z * (CHASSIS_RX + CHASSIS_RY));

    for (uint8_t i = 0; i < 4; i++)
    {
        this->motor_spd_radps[i] = this->wheels_spd[i] / CHASSIS_WHEEL_R;
        this->motor_spd_rpm[i] = this->motor_spd_radps[i]*30/3.14;
    }
}