#ifndef _BOARD_IMU_TASK_H
#define _BOARD_IMU_TASK_H

#include "board.h"
#include "filter.h"
#include "RTOS_Task.h"
#include "flash_var.h"
#include "MahonyAHRS.h"
#include "files_manager.h"
#include "led_task.h"
#include "Matrix.h"
#include "Fusion_AHRS.h"
<<<<<<< Updated upstream

=======
>>>>>>> Stashed changes

#define IMU_FLASH_ADDR 0x0000000FF
#define INS_YAW_ADDRESS_OFFSET    2
#define INS_PITCH_ADDRESS_OFFSET  1
#define INS_ROLL_ADDRESS_OFFSET   0
#define IMU_X_ADDRESS_OFFSET  0
#define IMU_Y_ADDRESS_OFFSET  1
#define IMU_Z_ADDRESS_OFFSET  2

#define IMU_INIT_OUT_TIME 100
#define IMU_CALI_TIM 4000
#define IMU_ACC_CALI_TIM 2000
#define IMU_ACC_CALI_PRE_TIM 1000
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

#define IMU_GYRO_Z_LPF 100
#define IMU_GYRO_Y_LPF 100
#define IMU_GYRO_X_LPF 100
#define IMU_ACC_Z_LPF 100
#define IMU_ACC_Y_LPF 100
#define IMU_ACC_X_LPF 100
#define IMU_USE_MAF_IF 0
#define IMU_GYRO_MAF_BUFF_LEN 3
#define IMU_ACC_MAF_BUFF_LEN 3

#define IMU_LOCAL_G 9.8035f
#define IMU_DEATH_ZOOM_IF 0
#define IMU_DEATH_ZOOM 0.009f

#define IMU_ACC_CALI 1

#define IMU_USE_FUSION 1
#define USB_OUT_IMU 0
class imu_calc : public RTOS_Task
{
public:
	typedef struct
    {
		float raw_gyro[3] = {0, 0,0};
        float gyro[3] = {0, 0,0};
		float raw_acc[3] = {0,0,0};
        float acc[3] = {0.0f};
        float imuQuat[4] = {1,0,0,0};
        float imuAngle[3] = {0.0f};  
		float yaw_overRound;	//
		float yaw_round;
		float last_yaw;
		float acc_m;
    }IMU_Data;
	IMU_Data attitude_data;
	
    typedef union
    {
        uint8_t data[36];
        struct
        {
            float pitch_gyro_offset;
            float yaw_gyro_offset;
            float roll_gyro_offset;
			float acc_x_factor;
			float acc_y_factor;
			float acc_z_factor;
			float acc_x_offset;
			float acc_y_offset;
			float acc_z_offset;

        } gyro_offset;
    } offset_dat;
    offset_dat IMU_Offset;
	
	float acc_cali_data[3][6] = {0};
	music_note acc_cali_voice[2];
	music_note acc_cali_end_voice[2];
	uint8_t acc_cali_index = 0; //0~6
	float K[6][6];
	float X[6][1] = {0};
	float Y[6][1];
	Matrix<6, 1> X_Mat = Matrix(X);
	file offset_file = file("0:imu");
	float imu_temp;
	uint8_t force_cali_flag : 1;
	uint8_t force_acc_cali_flag : 1;
	uint8_t ready_to_cali : 1;
	int8_t imu_state = 1;
	
	float out = 0;
	float err = 0;
	float err_l = 0;
	float err_ll = 0;
	
	/// @brief lpf filters fot imu
	Lpf2p lpf_gyro_z	;
	Lpf2p lpf_gyro_y	;
	Lpf2p lpf_gyro_x	;
	Lpf2p lpf_acc_z 	;
	Lpf2p lpf_acc_y 	;
	Lpf2p lpf_acc_x 	;

    MovingAverageFilter<float, IMU_GYRO_MAF_BUFF_LEN> maf_gyro_z;
	MovingAverageFilter<float, IMU_GYRO_MAF_BUFF_LEN> maf_gyro_y;
	MovingAverageFilter<float, IMU_GYRO_MAF_BUFF_LEN> maf_gyro_x;
	MovingAverageFilter<float, IMU_ACC_MAF_BUFF_LEN> maf_acc_z;
	MovingAverageFilter<float, IMU_ACC_MAF_BUFF_LEN> maf_acc_y;
	MovingAverageFilter<float, IMU_ACC_MAF_BUFF_LEN> maf_acc_x;
	
<<<<<<< Updated upstream
public:
	Cycle ImuCycle = Cycle();
	FusionAhrs ahrs; //Fusion解算设定
	float local_g ; //当地重力加速度数值

	// Fusion_AHRS输出欧拉角
	struct Fusion_Angle 
	{
=======
	FusionAhrs ahrs; //Fusion解算设定
	
	void taskInit() override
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
	}
	
  float local_g ; //当地重力加速度数值
  
  // Fusion_AHRS输出欧拉角
  struct Fusion_Angle 
  {
>>>>>>> Stashed changes
	float yaw ;
	float pitch ;
	float roll ;
	  
<<<<<<< Updated upstream
	}FusionAngle;

	struct fusion_temp
	{
=======
  }FusionAngle;
  
  struct fusion_temp
  {
>>>>>>> Stashed changes
	  float lastyaw ;
	  int roundnum ;
	  uint8_t get_localg = 0 ;
	  FusionOffset fusionOffset ;
	  FusionVector accelerometer ;
	  FusionVector gyroscope ;
	  uint8_t get_local_g = 0 ;
<<<<<<< Updated upstream
	}fusion_temp ;
	
	void Fusion_Init();
	void Fusion_Update();
	
=======
  }fusion_temp ;
  
  Cycle imu_cycle;
  float half_T;
>>>>>>> Stashed changes
public:
    imu_calc();
    
    void AHRS_update(float quat[4], float gyro[3], float accel[3]);
    void GetAngle(float q[4], float *yaw, float *pitch, float *roll);
	void Cali_Gyro();
	void Cali_Acc();
	void ACC_OffsetLegalityCheck();
	void ACC_Filter();
	void GYRO_Filter();
	void tempCtrl();
};

extern imu_calc board_imu;

#endif
