#include "Board_IMU_Task.h"
#include "vision_task.h"

imu_calc board_imu = imu_calc();

float gyro_dat_yaw;
float gyro_dat_pitch;
float gyro_dat_roll;
float imu_tem;
float *visionSendYaw, *visionSendPitch;
uint32_t imu_task_buffer[IMU_TASK_SIZE];

void Board_IMU_Task_Entry(void const *argument)
{
	osDelay(10);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
	board_imu.offset_file.read(board_imu.IMU_Offset.data, sizeof(board_imu.IMU_Offset.data));

	uint16_t init_tim = 0;
	while (BMI088_init())
	{
		osDelay(100);
		init_tim++;
		
	}
	if (board_imu.imu_state == IMU_INIT)
	{
		board_imu.imu_state = IMU_INIT_OK;
		H7_ctrBoard.board_state &= ~BOARD_IMU_INIT;
	}
	for (;;)
	{
		BMI088_read(board_imu.altitude_data.raw_gyro, board_imu.altitude_data.acc, &board_imu.imu_temp);
		uint64_t readImuTime = sysTimer_getTimeUs();
		gyro_dat_yaw = board_imu.altitude_data.raw_gyro[INS_YAW_ADDRESS_OFFSET];
		gyro_dat_pitch = board_imu.altitude_data.raw_gyro[INS_PITCH_ADDRESS_OFFSET];
		gyro_dat_roll = board_imu.altitude_data.raw_gyro[INS_ROLL_ADDRESS_OFFSET];
		if (board_imu.force_cali_flag)
		{
			for (uint8_t i = 0; i < 3; i++)
			{
				board_imu.altitude_data.gyro[i] = board_imu.altitude_data.raw_gyro[i];
			}

			// board_imu.altitude_data.gyro[INS_YAW_ADDRESS_OFFSET] = board_imu.filter_lpf_50.Apply(board_imu.altitude_data.raw_gyro[INS_YAW_ADDRESS_OFFSET]);
			board_imu.Cali_Gyro();
		}
		else
		{
			board_imu.altitude_data.raw_gyro[INS_YAW_ADDRESS_OFFSET] -= board_imu.IMU_Offset.gyro_offset.yaw_gyro_offset;
			board_imu.altitude_data.raw_gyro[INS_PITCH_ADDRESS_OFFSET] -= board_imu.IMU_Offset.gyro_offset.pitch_gyro_offset;
			board_imu.altitude_data.raw_gyro[INS_ROLL_ADDRESS_OFFSET] -= board_imu.IMU_Offset.gyro_offset.roll_gyro_offset;

			for (uint8_t i = 1; i < 3; i++)
			{
				board_imu.altitude_data.gyro[i] = board_imu.altitude_data.raw_gyro[i];
			}

			board_imu.altitude_data.gyro[INS_YAW_ADDRESS_OFFSET] = board_imu.filter_lpf_50.Apply(board_imu.altitude_data.raw_gyro[INS_YAW_ADDRESS_OFFSET]);
			board_imu.AHRS_update(board_imu.altitude_data.imuQuat, board_imu.altitude_data.gyro, board_imu.altitude_data.acc);
			board_imu.GetAngle(board_imu.altitude_data.imuQuat, board_imu.altitude_data.imuAngle + INS_YAW_ADDRESS_OFFSET, board_imu.altitude_data.imuAngle + INS_PITCH_ADDRESS_OFFSET, board_imu.altitude_data.imuAngle + INS_ROLL_ADDRESS_OFFSET);
			
		}

		visionSendYaw = &board_imu.altitude_data.imuAngle[INS_YAW_ADDRESS_OFFSET];
		visionSendPitch = &board_imu.altitude_data.imuAngle[INS_PITCH_ADDRESS_OFFSET];
		board_imu.tempCtrl();

		// vision
//		if (visionSendYaw != NULL && visionSendPitch != NULL)
//			vis_time_match.top(float(readImuTime) / 1e6f) << (vec2f({*visionSendYaw, *visionSendPitch}));

		board_vision.SerialPort_Send();
		
		osDelay(2);
	}
}

imu_calc::imu_calc() : RTOS_Task(Board_IMU_Task_Entry, osPriorityHigh, IMU_TASK_SIZE, imu_task_buffer)
{
	this->imu_state = IMU_INIT;
	H7_ctrBoard.board_state += BOARD_IMU_INIT;

	// some lpf to be selected for BMI088 IMU
	filter_lpf_50.SetCutoffFreq(500, 50);
	filter_lpf_100.SetCutoffFreq(500, 100);
	filter_lpf_150.SetCutoffFreq(500, 150);
	filter_lpf_200.SetCutoffFreq(500, 200);
	filter_lpf_250.SetCutoffFreq(500, 250);
	filter_lpf_300.SetCutoffFreq(500, 300);
	filter_lpf_350.SetCutoffFreq(500, 350);
	filter_lpf_400.SetCutoffFreq(500, 400);
	filter_lpf_450.SetCutoffFreq(500, 450);
}

void imu_calc::AHRS_update(float quat[4], float gyro[3], float accel[3])
{
	MahonyAHRSupdateIMU(quat, gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2]);
}

void imu_calc::GetAngle(float q[4], float *yaw, float *pitch, float *roll)
{
	*yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 2.0f * (q[0] * q[0] + q[1] * q[1]) - 1.0f) * 180 / 3.14;
	*pitch = asinf(-2.0f * (q[1] * q[3] - q[0] * q[2])) * 180 / 3.14;
	*roll = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 2.0f * (q[0] * q[0] + q[3] * q[3]) - 1.0f) * 180 / 3.14;
	
	if (*yaw - this->altitude_data.last_yaw < - 300)
	{
		this->altitude_data.yaw_round++;
	}
	if (*yaw - this->altitude_data.last_yaw >   300)
	{
		this->altitude_data.yaw_round--;
	}
	this->altitude_data.last_yaw = *yaw;
	this->altitude_data.yaw_overRound = *yaw + this->altitude_data.yaw_round * 360;
}

void imu_calc::Cali_Gyro()
{
	static uint16_t cali_tim = 0;
	static float gyro_sum[3];

	if (cali_tim == IMU_CALI_TIM)
	{
		IMU_Offset.gyro_offset.pitch_gyro_offset = gyro_sum[INS_PITCH_ADDRESS_OFFSET] / cali_tim;
		IMU_Offset.gyro_offset.yaw_gyro_offset = gyro_sum[INS_YAW_ADDRESS_OFFSET] / cali_tim;
		IMU_Offset.gyro_offset.roll_gyro_offset = gyro_sum[INS_ROLL_ADDRESS_OFFSET] / cali_tim;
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
			gyro_sum[i] += altitude_data.gyro[i];
		}

		cali_tim++;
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
