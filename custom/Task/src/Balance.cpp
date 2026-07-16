#include "Balance.h"
#include "Board_IMU_Task.h"
#include "my_math.h"
#include "sbus.h"
/*
 -22.3607  -29.4132 -153.0438  -25.7902   22.3607  213.3347
  -22.3607  -29.4132 -153.0438  -25.7902  -22.3607 -213.3347
  -10.0000   -6.9276   88.3081   10.8235
   -50.0000  -48.9045 -177.0140  -27.1869   22.3607  213.3347
    -3.1623  -10.7561  115.2541   11.3335
*/
float K[6] = {  -30.6228,  -35.1392,  -142.2080,   -12.0798,   50.3607, 10.3347};
float sum[6];
uint32_t balance_task_buf[BALANCE_TASK_SIZE];
//balanceTask bl_task;
//void balance_task_callback(void const* argument)
//{
//	while(1)
//	{
//		
//		bl_task.update();
//		osDelay(1);
//	}
//}
float zero_ang_k = 0.0001;
void balanceTask::update()
{
	
	if (m_ctrl_index)
{
		
		
		x_speed = (-left_m.motor_info.speed + right_m.motor_info.speed)*Diameter ;
	
		x_pose = (-left_m.motor_info.angle + right_m.motor_info.angle)*Diameter;
		angle_x = board_imu.attitude_data.imuAngle[1]*PI/180;
		gyro_x = board_imu.attitude_data.gyro[1];
		angle_z = board_imu.attitude_data.imuAngle[2]*PI/180;
		gyro_z = board_imu.attitude_data.gyro[2];
		
		//Target_angle_x += x_speed*zero_ang_k;
		uint8_t i = 0;
		sum[i] = K[i]*(x_pose - Target_x_pose);
		i++;
		sum[i] = K[i]*(x_speed - Target_x_speed);
		i++;
		sum[i] = K[i]*(angle_x-Target_angle_x);
		i++;
		sum[i] = K[i]*gyro_x;
		i++;
		sum[i] = K[i]*(angle_z - Target_z_angle);
		i++;
		sum[i] = K[i]*(gyro_z-Target_gyro_z);
		i++;
		
		Target_x_speed = -0.003f*board_rc.remoter.main_channels.ele;
		
		static float last_rud = 0;
		static float last_spd = 0;
		Target_z_angle -= 0.0001f*board_rc.remoter.main_channels.rud;
		if (abs(board_rc.remoter.main_channels.rud) < 25 && abs(last_rud) > 25)
		{
			Target_z_angle = angle_z;
		}
		last_rud = board_rc.remoter.main_channels.rud;
		if ((abs(x_speed) > 5 || abs(Target_x_speed) > 0.2f) && run_mode != bl_deforce)
		{
			run_mode = bl_spd;
		}
		if (H7_ctrBoard.deforceFlag)
		{
			run_mode = bl_deforce;
		}
		if (run_mode == bl_pos)
		{
			
			
	//		left_m_out = -(sum[0] + sum[1] + sum[2] + sum[3] + sum[4] + sum[5]);
	//		right_m_out = -(sum[0] + sum[1] + sum[2] + sum[3] - sum[4] - sum[5]);
			left_m_out = -(1*(sum[0] + sum[1])+1*(sum[2] + sum[3])) + 1*(sum[4] + sum[5]);
			right_m_out = -(1*(sum[0] + sum[1])+ 1*(sum[2] + sum[3])) - 1*(sum[4] + sum[5]);
		}
		if (run_mode == bl_spd)
		{
			left_m_out = (-(1*(sum[1])+1*(sum[2] + sum[3])) + 1*(sum[4] + sum[5]))*12/H7_ctrBoard.pw_voltage;
			right_m_out = (-(1*(sum[1])+ 1*(sum[2] + sum[3])) - 1*(sum[4] + sum[5]))*12/H7_ctrBoard.pw_voltage;
			if (abs(x_speed) < 5 && (abs(last_spd) > 0.2f && abs(Target_x_speed) < 0.2f))
			{
				Target_x_pose = x_pose;
				run_mode = bl_pos;
			}
		}
		last_spd = Target_x_speed;
		if (run_mode == bl_deforce)
		{
			left_m_out = 0;
			right_m_out = 0;
			if (!H7_ctrBoard.deforceFlag)
			{
				Target_z_angle = angle_z;
				Target_x_pose = x_pose;
				run_mode = bl_pos;
			}
		}
		
		
	}
	
	if (m_ctrl_index)
	{
		
		left_m.set_current(LIMIT(-left_m_out*out_put_gain, -4, 4));
	}
	else
	{
		right_m.set_current(LIMIT(right_m_out*out_put_gain, -4, 5));
	}
	m_ctrl_index = !m_ctrl_index;
}
