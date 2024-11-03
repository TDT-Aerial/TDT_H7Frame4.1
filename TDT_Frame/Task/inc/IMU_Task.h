#ifndef _IMU_TASK_H
#define _IMU_TASK_H

#include "board.h"




class imu_calc : public RTOS_Task
{
    #define IMU_FLASH_ADDR 0x000000002
#define INS_YAW_ADDRESS_OFFSET    0
#define INS_PITCH_ADDRESS_OFFSET  1
#define INS_ROLL_ADDRESS_OFFSET   2
	
public:
    imu_calc();
    typedef struct
    {
        float gyro[3] = {1.0f, 0,0};
        float acc[3] = {0.0f};
        float imuQuat[4] = {0.0f};
        float imuAngle[3] = {0.0f};        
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
    flash_data offset_dat_flash = flash_data(IMU_Offset.data, IMU_FLASH_ADDR, sizeof(IMU_Offset));
	
	float imu_temp;
	uint8_t force_cali_flag : 1;

    void AHRS_update(float quat[4], float gyro[3], float accel[3]);
    void GetAngle(float q[4], float *yaw, float *pitch, float *roll);
	void Cali_Gyro();
};


#endif
