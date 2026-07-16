#include "Board_IMU_Task.h"
#include "vision_task.h"
#include "my_math.h"

imu_calc board_imu = imu_calc();

float gyro_dat_yaw;
float gyro_dat_pitch;
float gyro_dat_roll;
float imu_tem;

uint32_t imu_task_buffer[IMU_TASK_SIZE];



void Board_IMU_Task_Entry(void const *argument)
{
	osDelay(10);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
	board_imu.offset_file.read(board_imu.IMU_Offset.data, sizeof(board_imu.IMU_Offset.data));
	board_imu.ACC_OffsetLegalityCheck();
	uint16_t init_tim = 0;
	board_imu.acc_cali_voice[0] = {CROTCHET_LENGTH, 1, 0};
	board_imu.acc_cali_voice[1] = {CROTCHET_LENGTH, 3, 0};
	board_imu.acc_cali_end_voice[0] = {CROTCHET_LENGTH, 3, 0};
	board_imu.acc_cali_end_voice[1] = {CROTCHET_LENGTH, 1, 0};
	

	
	while (BMI088_init())
	{
		osDelay(100);
		init_tim++;
		
	}
	if (board_imu.imu_state == IMU_INIT)
	{
		board_imu.Fusion_Init();
		board_imu.imu_state = IMU_INIT_OK;
		H7_ctrBoard.board_state &= ~BOARD_IMU_INIT;
	}
	for (;;)
	{
		board_imu.half_T = board_imu.imu_cycle.get_Cycle_S()/2;
		float readImuTime = sysTimer_getTimeS();
		BMI088_read(board_imu.attitude_data.raw_gyro, board_imu.attitude_data.raw_acc, &board_imu.imu_temp);
		readImuTime += sysTimer_getTimeS();
		readImuTime /= 2;
		gyro_dat_yaw = board_imu.attitude_data.raw_gyro[IMU_Z_ADDRESS_OFFSET];
		gyro_dat_pitch = board_imu.attitude_data.raw_gyro[IMU_X_ADDRESS_OFFSET];
		gyro_dat_roll = board_imu.attitude_data.raw_gyro[IMU_Y_ADDRESS_OFFSET];
		if (board_imu.force_cali_flag)
		{
			for (uint8_t i = 0; i < 3; i++)
			{
				board_imu.attitude_data.gyro[i] = board_imu.attitude_data.raw_gyro[i];
				//board_imu.attitude_data.acc[i] = board_imu.attitude_data.raw_acc[i];
			}
			board_imu.Cali_Gyro();
		}
		else if (board_imu.force_acc_cali_flag)
		{
			
			board_imu.Cali_Acc();
		}
		else
		{

			board_imu.GYRO_Filter();
			board_imu.ACC_Filter();
			
			board_imu.AHRS_update(board_imu.attitude_data.imuQuat, board_imu.attitude_data.gyro, board_imu.attitude_data.acc);
			
			board_imu.GetAngle(board_imu.attitude_data.imuQuat, board_imu.attitude_data.imuAngle + INS_YAW_ADDRESS_OFFSET, board_imu.attitude_data.imuAngle + INS_PITCH_ADDRESS_OFFSET, board_imu.attitude_data.imuAngle + INS_ROLL_ADDRESS_OFFSET);
			
		}

		
		board_imu.tempCtrl();
<<<<<<< Updated upstream
		board_vision.vis_send_yaw = board_imu.FusionAngle.yaw;
		board_vision.vis_send_pit = board_imu.FusionAngle.roll;
=======
		board_vision.vis_send_yaw = board_imu.attitude_data.imuAngle[INS_YAW_ADDRESS_OFFSET];
		board_vision.vis_send_pit = board_imu.attitude_data.imuAngle[INS_ROLL_ADDRESS_OFFSET];
		board_vision.vis_send_roll = board_imu.attitude_data.imuAngle[INS_PITCH_ADDRESS_OFFSET];
>>>>>>> Stashed changes
		board_vision.imu_tim = readImuTime;
		static uint8_t i = 0;
		i++;
		if (i == 10)
		{
			i = 0;
			board_vision.SerialPort_Send();
		}
		
		osDelay(2);
	}
}



imu_calc::imu_calc() : RTOS_Task(Board_IMU_Task_Entry, osPriorityHigh, IMU_TASK_SIZE, imu_task_buffer)
{
	this->imu_state = IMU_INIT;
	H7_ctrBoard.board_state += BOARD_IMU_INIT;

	// some lpf to be selected for BMI088 IMU
	lpf_gyro_z.SetCutoffFreq(500, IMU_GYRO_Z_LPF);
	lpf_gyro_x.SetCutoffFreq(500, IMU_GYRO_X_LPF);
	lpf_gyro_y.SetCutoffFreq(500, IMU_GYRO_Y_LPF);
	lpf_acc_x.SetCutoffFreq(500, IMU_ACC_X_LPF);
	lpf_acc_y.SetCutoffFreq(500, IMU_ACC_Y_LPF);
	lpf_acc_z.SetCutoffFreq(500, IMU_ACC_Z_LPF);

}

void imu_calc::AHRS_update(float quat[4], float gyro[3], float accel[3])
{
#if !IMU_USE_FUSION
	MahonyAHRSupdateIMU(quat, gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2]);
<<<<<<< Updated upstream
	local_g = this->attitude_data.acc_m;
	float g0, g1, g2;
	g0 = gyro[0]*180/3.14;
	g1 = gyro[1]*180/3.14;
	g2 = gyro[2]*180/3.14;
	this->fusion_temp.gyroscope = {g0, g1, g2}; // actual gyroscope data in degrees/s
	this->fusion_temp.gyroscope = FusionOffsetUpdate(&this->fusion_temp.fusionOffset,this->fusion_temp.gyroscope) ;
	this->fusion_temp.accelerometer = {accel[0]/local_g, accel[1]/local_g, accel[2]/local_g}; //actual accelerometer data in g

	FusionAhrsUpdateNoMagnetometer(&ahrs, this->fusion_temp.gyroscope, this->fusion_temp.accelerometer, (float)ImuCycle.get_Cycle()/1e6f);
=======
#else	
	local_g = attitude_data.acc_m;
	for (uint8_t i = 0; i < 3; i++)
	{
		this->fusion_temp.gyroscope.array[i] = gyro[i]*180/3.14;
	}
//	float gyro0 = gyro[0]*180/3.14;
//	float gyro1 = gyro[0]*180/3.14;
//	float gyro2 = gyro[0]*180/3.14;
//	this->fusion_temp.gyroscope = {gyro0, gyro1, gyro2}; // actual gyroscope data in degrees/s
	this->fusion_temp.gyroscope = FusionOffsetUpdate(&this->fusion_temp.fusionOffset,this->fusion_temp.gyroscope) ;
	this->fusion_temp.accelerometer = {accel[0]/local_g, accel[1]/local_g, accel[2]/local_g}; //actual accelerometer data in g

	FusionAhrsUpdateNoMagnetometer(&ahrs, this->fusion_temp.gyroscope, this->fusion_temp.accelerometer, half_T*2);
>>>>>>> Stashed changes

	const FusionEuler euler = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&ahrs));
	
	euler.angle.yaw - fusion_temp.lastyaw >= 200 ? fusion_temp.roundnum -= 1 : fusion_temp.roundnum = fusion_temp.roundnum;
	euler.angle.yaw - fusion_temp.lastyaw <= -200 ? fusion_temp.roundnum += 1 : fusion_temp.roundnum = fusion_temp.roundnum;

	
	FusionAngle.yaw = euler.angle.yaw + 360 * fusion_temp.roundnum ;
	FusionAngle.roll = euler.angle.roll ;
	FusionAngle.pitch = euler.angle.pitch ;
	
	fusion_temp.lastyaw = euler.angle.yaw ;
<<<<<<< Updated upstream
}

void imu_calc::Fusion_Init()
{
	FusionAhrsInitialise(&ahrs);
	 // Set AHRS algorithm settings
    const FusionAhrsSettings settings = {
            .convention = FusionConventionNwu,
            .gain = 0.5f,
            .gyroscopeRange = 2000.0f, /* gyroscope range in degrees/s */
            .accelerationRejection = 10.0f,
            .recoveryTriggerPeriod = 3 * 500, 
    };
    FusionAhrsSetSettings(&ahrs, &settings);
	FusionOffsetInitialise(&this->fusion_temp.fusionOffset , 500) ;
=======
#endif
>>>>>>> Stashed changes
}

void imu_calc::GetAngle(float q[4], float *yaw, float *pitch, float *roll)
{
#if !IMU_USE_FUSION
	*yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 2.0f * (q[0] * q[0] + q[1] * q[1]) - 1.0f) * 180 / 3.14;
	*pitch = asinf(-2.0f * (q[1] * q[3] - q[0] * q[2])) * 180 / 3.14;
	*roll = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 2.0f * (q[0] * q[0] + q[3] * q[3]) - 1.0f) * 180 / 3.14;
	
	if (*yaw - this->attitude_data.last_yaw < - 300)
	{
		this->attitude_data.yaw_round++;
	}
	if (*yaw - this->attitude_data.last_yaw >   300)
	{
		this->attitude_data.yaw_round--;
	}
	this->attitude_data.last_yaw = *yaw;
	this->attitude_data.yaw_overRound = *yaw + this->attitude_data.yaw_round * 360;
#else
	*yaw = this->FusionAngle.yaw;
	*pitch = this->FusionAngle.pitch;
	*roll = this->FusionAngle.roll;
	this->attitude_data.yaw_overRound = this->FusionAngle.yaw;
	for (uint8_t i = 0; i < 4; i++)
	{
		q[i] = this->ahrs.quaternion.array[i];

	}
#if USB_OUT_IMU
	USB_printf("%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n", q[0],q[1],q[2],q[3],*pitch,*roll,*yaw);
#endif
	
#endif
}

void imu_calc::ACC_Filter()
{
	attitude_data.acc[IMU_X_ADDRESS_OFFSET] = (attitude_data.raw_acc[IMU_X_ADDRESS_OFFSET] - this->IMU_Offset.gyro_offset.acc_x_offset)/this->IMU_Offset.gyro_offset.acc_x_factor;
	attitude_data.acc[IMU_Y_ADDRESS_OFFSET] = (attitude_data.raw_acc[IMU_Y_ADDRESS_OFFSET] - this->IMU_Offset.gyro_offset.acc_y_offset)/this->IMU_Offset.gyro_offset.acc_y_factor;
	attitude_data.acc[IMU_Z_ADDRESS_OFFSET] = (attitude_data.raw_acc[IMU_Z_ADDRESS_OFFSET] - this->IMU_Offset.gyro_offset.acc_z_offset)/this->IMU_Offset.gyro_offset.acc_z_factor;
	

#if IMU_USE_MAF_IF
	attitude_data.acc[IMU_X_ADDRESS_OFFSET] = maf_acc_x.process(attitude_data.acc[IMU_X_ADDRESS_OFFSET]);
	attitude_data.acc[IMU_Y_ADDRESS_OFFSET] = maf_acc_y.process(attitude_data.acc[IMU_Y_ADDRESS_OFFSET]);
	attitude_data.acc[IMU_Z_ADDRESS_OFFSET] = maf_acc_z.process(attitude_data.acc[IMU_Z_ADDRESS_OFFSET]);
#endif

	attitude_data.acc[IMU_X_ADDRESS_OFFSET] = lpf_acc_x.Apply(attitude_data.acc[IMU_X_ADDRESS_OFFSET]);
	attitude_data.acc[IMU_Y_ADDRESS_OFFSET] = lpf_acc_y.Apply(attitude_data.acc[IMU_Y_ADDRESS_OFFSET]);
	attitude_data.acc[IMU_Z_ADDRESS_OFFSET] = lpf_acc_z.Apply(attitude_data.acc[IMU_Z_ADDRESS_OFFSET]);
	
	attitude_data.acc_m = sqrt(attitude_data.acc[IMU_X_ADDRESS_OFFSET]*attitude_data.acc[IMU_X_ADDRESS_OFFSET] +
	attitude_data.acc[IMU_Y_ADDRESS_OFFSET]*attitude_data.acc[IMU_Y_ADDRESS_OFFSET] +
	attitude_data.acc[IMU_Z_ADDRESS_OFFSET]*attitude_data.acc[IMU_Z_ADDRESS_OFFSET] );
}

void imu_calc::GYRO_Filter()
{

	attitude_data.raw_gyro[IMU_X_ADDRESS_OFFSET] = lpf_gyro_x.Apply(attitude_data.raw_gyro[IMU_X_ADDRESS_OFFSET]);
	attitude_data.raw_gyro[IMU_Y_ADDRESS_OFFSET] = lpf_gyro_y.Apply(attitude_data.raw_gyro[IMU_Y_ADDRESS_OFFSET]);
	attitude_data.raw_gyro[IMU_Z_ADDRESS_OFFSET] = lpf_gyro_z.Apply(attitude_data.raw_gyro[IMU_Z_ADDRESS_OFFSET]);

#if IMU_USE_MAF_IF
	attitude_data.raw_gyro[IMU_X_ADDRESS_OFFSET] = maf_gyro_x.process(attitude_data.raw_gyro[IMU_X_ADDRESS_OFFSET]);
	attitude_data.raw_gyro[IMU_Y_ADDRESS_OFFSET] = maf_gyro_y.process(attitude_data.raw_gyro[IMU_Y_ADDRESS_OFFSET]);
	attitude_data.raw_gyro[IMU_Z_ADDRESS_OFFSET] = maf_gyro_z.process(attitude_data.raw_gyro[IMU_Z_ADDRESS_OFFSET]);

#endif

	
#if IMU_DEATH_ZOOM_IF
	attitude_data.gyro[IMU_X_ADDRESS_OFFSET] = DEATH_ZOOM(attitude_data.raw_gyro[IMU_X_ADDRESS_OFFSET] - board_imu.IMU_Offset.gyro_offset.pitch_gyro_offset, IMU_DEATH_ZOOM);
	attitude_data.gyro[IMU_Y_ADDRESS_OFFSET] = DEATH_ZOOM(attitude_data.raw_gyro[IMU_Y_ADDRESS_OFFSET] - board_imu.IMU_Offset.gyro_offset.roll_gyro_offset, IMU_DEATH_ZOOM);
	attitude_data.gyro[IMU_Z_ADDRESS_OFFSET] = DEATH_ZOOM(attitude_data.raw_gyro[IMU_Z_ADDRESS_OFFSET] - board_imu.IMU_Offset.gyro_offset.yaw_gyro_offset, IMU_DEATH_ZOOM);
#else
	board_imu.attitude_data.gyro[IMU_Z_ADDRESS_OFFSET] = board_imu.attitude_data.raw_gyro[IMU_Z_ADDRESS_OFFSET] - board_imu.IMU_Offset.gyro_offset.yaw_gyro_offset;
	board_imu.attitude_data.gyro[IMU_X_ADDRESS_OFFSET] = board_imu.attitude_data.raw_gyro[IMU_X_ADDRESS_OFFSET] - board_imu.IMU_Offset.gyro_offset.pitch_gyro_offset;
	board_imu.attitude_data.gyro[IMU_Y_ADDRESS_OFFSET] = board_imu.attitude_data.raw_gyro[IMU_Y_ADDRESS_OFFSET] - board_imu.IMU_Offset.gyro_offset.roll_gyro_offset;
#endif
}


void imu_calc::Cali_Acc()
{
	static uint16_t cali_tim = 0;
	static float acc_sum[3];

	if (cali_tim == IMU_CALI_TIM)
	{
		board_led.playMusic(board_imu.acc_cali_end_voice, 2);
		
		for (uint8_t i = 0; i < 3; i++)
		{
			acc_cali_data[i][this->acc_cali_index] = acc_sum[i] / (cali_tim - (float)IMU_ACC_CALI_PRE_TIM);
		}
		this->acc_cali_index ++;
		cali_tim = 0;
		ready_to_cali = 0;
		if (this->acc_cali_index == 6)
		{
			
			for (uint8_t i = 0; i < 6; i++)
			{
				K[i][0] = acc_cali_data[IMU_Y_ADDRESS_OFFSET][i] * acc_cali_data[IMU_Y_ADDRESS_OFFSET][i];
				K[i][1] = acc_cali_data[IMU_Z_ADDRESS_OFFSET][i] * acc_cali_data[IMU_Z_ADDRESS_OFFSET][i];
				K[i][2] = acc_cali_data[IMU_X_ADDRESS_OFFSET][i];
				K[i][3] = acc_cali_data[IMU_Y_ADDRESS_OFFSET][i];
				K[i][4] = acc_cali_data[IMU_Z_ADDRESS_OFFSET][i];
				K[i][5] =  1;
				
				Y[i][0] = -acc_cali_data[IMU_X_ADDRESS_OFFSET][i] * acc_cali_data[IMU_X_ADDRESS_OFFSET][i];
			}
			Matrix<6, 6> K_Mat = Matrix(K);
			
			Matrix<6, 1> Y_Mat = Matrix(Y);
			X_Mat = (K_Mat.transpose()*K_Mat).inv()*K_Mat.transpose()*Y_Mat;
			this->IMU_Offset.gyro_offset.acc_x_offset = -X_Mat.data[2][0]/2;
			this->IMU_Offset.gyro_offset.acc_y_offset = -X_Mat.data[3][0]/(2 * X_Mat.data[0][0]);
			this->IMU_Offset.gyro_offset.acc_z_offset = -X_Mat.data[4][0]/(2 * X_Mat.data[1][0]);
			this->IMU_Offset.gyro_offset.acc_x_factor = my_sqrt(this->IMU_Offset.gyro_offset.acc_x_offset* this->IMU_Offset.gyro_offset.acc_x_offset +
				 X_Mat.data[0][0]*this->IMU_Offset.gyro_offset.acc_y_offset*this->IMU_Offset.gyro_offset.acc_y_offset + 
					 X_Mat.data[1][0]*this->IMU_Offset.gyro_offset.acc_z_offset*this->IMU_Offset.gyro_offset.acc_z_offset -
						 X_Mat.data[5][0]) / IMU_LOCAL_G;
			this->IMU_Offset.gyro_offset.acc_y_factor = my_sqrt(this->IMU_Offset.gyro_offset.acc_x_factor * this->IMU_Offset.gyro_offset.acc_x_factor /  X_Mat.data[0][0]);
			this->IMU_Offset.gyro_offset.acc_z_factor = my_sqrt(this->IMU_Offset.gyro_offset.acc_x_factor * this->IMU_Offset.gyro_offset.acc_x_factor /  X_Mat.data[1][0]);
			force_acc_cali_flag = 0;
			imu_state = IMU_INIT_OK;
			H7_ctrBoard.board_state -= BOARD_IMU_CALI;
			this->acc_cali_index = 0;
		}
		
	}
	else if (ready_to_cali)
	{
		if (cali_tim == IMU_ACC_CALI_PRE_TIM)
		{
			board_led.playMusic(board_imu.acc_cali_voice, 2);
		}
		if (cali_tim >= IMU_ACC_CALI_PRE_TIM)
		{
			for (uint8_t i = 0; i < 3; i++)
			{
				acc_sum[i] += attitude_data.raw_acc[i];
			}
		}
		else
		{
			for (uint8_t i = 0; i < 3; i++)
			{
				acc_sum[i] = 0;
			}
		}
		H7_ctrBoard.board_state |= BOARD_IMU_CALI;
		imu_state = IMU_CALI;
		cali_tim++;
	}
}
void imu_calc::Cali_Gyro()
{
	static uint16_t cali_tim = 0;
	static float gyro_sum[3];

	if (cali_tim == IMU_CALI_TIM)
	{
		IMU_Offset.gyro_offset.pitch_gyro_offset = gyro_sum[IMU_X_ADDRESS_OFFSET] / cali_tim;
		IMU_Offset.gyro_offset.yaw_gyro_offset = gyro_sum[IMU_Z_ADDRESS_OFFSET] / cali_tim;
		IMU_Offset.gyro_offset.roll_gyro_offset = gyro_sum[IMU_Y_ADDRESS_OFFSET] / cali_tim;
		force_cali_flag = 0;
		imu_state = IMU_INIT_OK;
		H7_ctrBoard.board_state -= BOARD_IMU_CALI;
		htim3.Instance->CCR4 = 0;

		board_imu.offset_file.write(board_imu.IMU_Offset.data, sizeof(board_imu.IMU_Offset.data));
		while (board_imu.offset_file.file_busy())
		{
			osDelay(1);
		}
		H7_ctrBoard.force_reboot = 1;
	}
	else
	{

		imu_state = IMU_CALI;
		H7_ctrBoard.board_state |= BOARD_IMU_CALI;
		for (uint8_t i = 0; i < 3; i++)
		{
			gyro_sum[i] += attitude_data.gyro[i];
		}

		cali_tim++;
	}
}

void imu_calc::ACC_OffsetLegalityCheck()
{
	if (IMU_Offset.gyro_offset.acc_x_factor==0)
	{
		IMU_Offset.gyro_offset.acc_x_factor = 1;
	}
	if (IMU_Offset.gyro_offset.acc_y_factor==0)
	{
		IMU_Offset.gyro_offset.acc_y_factor = 1;
	}
	if (IMU_Offset.gyro_offset.acc_z_factor==0)
	{
		IMU_Offset.gyro_offset.acc_z_factor = 1;
	}
}

void imu_calc::tempCtrl()
{
	err_ll = err_l;
	err_l = err;
	err = IMU_TEMP_DEST - imu_temp;
	out = KP * err + KI * (err + err_l + err_ll) + KD * (err - err_l);
	if (out > MAX_OUT)
		out = MAX_OUT;
	if (out < 0)
		out = 0.f;
	htim3.Instance->CCR4 = (uint16_t)out;
	imu_tem = imu_temp;
}
