#ifndef _BOARD_IMU_TASK_H
#define _BOARD_IMU_TASK_H

#include "board.h"
#include "filter.h"
#include "RTOS_Task.h"
#include "flash_var.h"
#include "MahonyAHRS.h"
#include "files_manager.h"
#define IMU_FLASH_ADDR 0x0000000FF
#define INS_YAW_ADDRESS_OFFSET    0
#define INS_PITCH_ADDRESS_OFFSET  1
#define INS_ROLL_ADDRESS_OFFSET   2

#define IMU_INIT_OUT_TIME 100
#define IMU_CALI_TIM 2000

#define IMU_CALI 2
#define IMU_INIT 1
#define IMU_INIT_OK 0
#define IMU_INIT_FAIL_OUT_TIME -1
#define IMU_INIT_FAIL_NO_OFFSET -2

#define IMU_TEMP_DEST 50.f
#define KP          100.f
#define KI          50.f
#define KD          10.f
#define MAX_OUT     500
#define IMU_TASK_SIZE 1024
class imu_calc : public RTOS_Task
{
public:
	typedef struct
    {
		float raw_gyro[3] = {0, 0,0};
        float gyro[3] = {0, 0,0};
        float acc[3] = {0.0f};
        float imuQuat[4] = {1,0,0,0};
        float imuAngle[3] = {0.0f};  
		float yaw_overRound;
		float yaw_round;
		float last_yaw;
    }IMU_Data;
	IMU_Data altitude_data;
	
    typedef union
    {
        uint8_t data[12];
        struct
        {
            float pitch_gyro_offset;
            float yaw_gyro_offset;
            float roll_gyro_offset;

        } gyro_offset;
    } offset_dat;
    offset_dat IMU_Offset;
	
	//flash_data offset_dat_flash = flash_data(IMU_Offset.data, IMU_FLASH_ADDR, sizeof(IMU_Offset));
	file offset_file = file("0:offset.dat");
	float imu_temp;
	uint8_t force_cali_flag : 1;
	int8_t imu_state = 1;
	
	float out = 0;
	float err = 0;
	float err_l = 0;
	float err_ll = 0;
	
	Lpf2p filter_lpf_50 ;
	Lpf2p filter_lpf_100 ;
	Lpf2p filter_lpf_150 ;
	Lpf2p filter_lpf_200 ;
	Lpf2p filter_lpf_250 ;
	Lpf2p filter_lpf_300 ;
	Lpf2p filter_lpf_350 ;
	Lpf2p filter_lpf_400 ;
	Lpf2p filter_lpf_450 ;

public:
    imu_calc();
    
    void AHRS_update(float quat[4], float gyro[3], float accel[3]);
    void GetAngle(float q[4], float *yaw, float *pitch, float *roll);
	void Cali_Gyro();
	void tempCtrl();
};

extern imu_calc board_imu;

#endif
