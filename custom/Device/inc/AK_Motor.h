#ifndef _AK_MOTOR_H
#define _AK_MOTOR_H

#include "board.h"
#include "HashTable.h"
#include "CAN_Msg.h"
#include "Controller.h"
/**
 * @brief 控制模式枚举 - 根据文档第24页
 */
typedef enum {
    CAN_PACKET_SET_DUTY = 0,           // 占空比模式
    CAN_PACKET_SET_CURRENT,            // 电流环模式
    CAN_PACKET_SET_CURRENT_BRAKE,      // 电流刹车模式
    CAN_PACKET_SET_RPM,                // 转速模式
    CAN_PACKET_SET_POS,                // 位置模式
    CAN_PACKET_SET_ORIGIN_HERE,        // 设置原点模式
    CAN_PACKET_SET_POS_SPD,            // 位置速度环模式
	CAN_PACKET_EMPTY = 0x29
} CAN_PACKET_ID;
/**
 * @brief 电机控制参数结构体
 */
typedef struct {
    uint8_t motor_id;
    float max_position;     // 最大位置限制（度）
    float max_velocity;     // 最大速度限制（ERPM）
    float max_current;      // 最大电流限制（A）
    uint8_t enabled;        // 使能状态
	
} motor_config_t;

/* 提取电机ID和控制模式的宏 */
#define GET_MOTOR_ID(ext_id)         ((ext_id) & 0xFF)          // 低8位为电机ID
#define GET_CONTROL_MODE(ext_id)     (((ext_id) >> 8) & 0xFF)   // 8-15位为控制模式
						/**
 * @brief 电机故障码枚举 - 根据文档第33页
 */
typedef enum {
    FAULT_CODE_NONE = 0,
    FAULT_CODE_OVER_VOLTAGE,           // 过压
    FAULT_CODE_UNDER_VOLTAGE,          // 欠压
    FAULT_CODE_DRV,                    // 驱动故障
    FAULT_CODE_ABS_OVER_CURRENT,       // 电机过流
    FAULT_CODE_OVER_TEMP_FET,          // MOS过温
    FAULT_CODE_OVER_TEMP_MOTOR,        // 电机过温
    FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE, // 驱动过压
    FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE, // 驱动欠压
    FAULT_CODE_MCU_UNDER_VOLTAGE,      // MCU欠压
    FAULT_CODE_ENCODER_SPI,            // SPI编码器故障
    FAULT_CODE_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE, // 编码器超限
    FAULT_CODE_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE, // 编码器超限
    FAULT_CODE_FLASH_CORRUPTION,       // FLASH故障
    FAULT_CODE_UNBALANCED_CURRENTS,    // 电流不平衡
} mc_fault_code;

/* 电机状态结构体 */
typedef struct {
    float position;            // 位置（度）
	float position_overround;
	int32_t round_cnt;
	float last_position;       // 位置（度）
    float speed;               // 速度（RPM）
    float current;             // 电流（A）
    int8_t temperature;       // 温度（℃）
    mc_fault_code error_code;        // 错误码
	CAN_PACKET_ID run_mod;
} Motor_Status_t;

typedef enum
{
	cur,
	spd,
	pos
}ak_ctr_mod;



/* Exported constants --------------------------------------------------------*/

// 电机参数限制
#define AK_MOTOR_POSITION_MIN      (-36000.0f)    // 最小位置 -36000°
#define AK_MOTOR_POSITION_MAX      (36000.0f)     // 最大位置 36000°
#define AK_MOTOR_POSITION_ROUND    (360.0f)
#define AK_MOTOR_VELOCITY_MIN      (-100000.0f)   // 最小速度 -100000 ERPM
#define AK_MOTOR_VELOCITY_MAX      (100000.0f)    // 最大速度 100000 ERPM
#define AK_MOTOR_CURRENT_MIN       (-60.0f)       // 最小电流 -60A
#define AK_MOTOR_CURRENT_MAX       (60.0f)        // 最大电流 60A

// 默认控制参数
#define AK_DEFAULT_MAX_VELOCITY    (5000.0f)      // 默认最大速度
#define AK_DEFAULT_ACCELERATION    (10000.0f)     // 默认加速度
#define AK_MSG_NUM 30
#define AK_TIMEOUT_TIM 0.5f
class AK_RxMsg
{
public:
	CAN_Port canPort;
//	FDCAN_HandleTypeDef *hfdcan;
	uint8_t AK_id;
	uint64_t recvTime;
	float recvTime_f;
	float recvFreq;
//	uint8_t data[8];
public:
	static HashTable<uint8_t, AK_RxMsg*, AK_MSG_NUM> AK_msg_hash1;
	static HashTable<uint8_t, AK_RxMsg*, AK_MSG_NUM> AK_msg_hash2;
	static HashTable<uint8_t, AK_RxMsg*, AK_MSG_NUM> AK_msg_hash3;


	AK_RxMsg(CAN_Port canPort_, uint8_t AK_id_);
	AK_RxMsg(){};
	static void AK_Msg_Handler(uint32_t can_id, CAN_Port port_, uint8_t* data);
	virtual void calc(uint32_t raw_id, uint8_t* data){};
	
	
};
class AK_Motor : public AK_RxMsg
{
public:
	static AK_Motor* AK_Motor_list[AK_MSG_NUM];
	static uint8_t AK_Motor_Num ;
	Motor_Status_t status;
	motor_config_t config;
	
	
	uint8_t online_flag;

	uint8_t over_round_if;
	uint8_t id;
	ak_ctr_mod ctr_mod;
	uint8_t set_orgin_flag;
	float zero_position;
	float current_t;
	float speed_t;
	float position_t;
	Controller* angleController = NULL;
	Controller* speedController = NULL;
	AK_Motor(CAN_Port port, uint8_t id_, uint8_t over_round_if_) : AK_RxMsg(port, id_), id(id_), over_round_if(over_round_if_)
	{
		AK_Motor::AK_Motor_list[AK_Motor::AK_Motor_Num] = this;
		AK_Motor::AK_Motor_Num++;
	}
	void calc(uint32_t raw_id, uint8_t* data) override;
	void cmd_cur(float cur);
	void cmd_rpm(float rpm);
	void cmd_pos(float pos);
	void cmd_set_orgin();
	void set_orgin();
	void buffer_append_int32(uint8_t* buffer, int32_t number, int32_t *index)
	{
		buffer[(*index)++] = (number >> 24) & 0xFF;
		buffer[(*index)++] = (number >> 16) & 0xFF;
		buffer[(*index)++] = (number >> 8) & 0xFF;
		buffer[(*index)++] = number & 0xFF;
	}

	void buffer_append_int16(uint8_t* buffer, int16_t number, int32_t *index)
	{
		buffer[(*index)++] = (number >> 8) & 0xFF;
		buffer[(*index)++] = number & 0xFF;
	}
	void set_cur(float val)
	{
		this->ctr_mod = cur;
		this->current_t = val;
	}
	void set_spd(float val)
	{
		this->ctr_mod = spd;
		this->speed_t = val;
	}
	void set_pos(float val)
	{
		this->ctr_mod = pos;
		this->position_t = val;
	}
	void update(void);
	static void motor_ring(void);
};

#endif
