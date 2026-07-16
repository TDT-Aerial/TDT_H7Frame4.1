#ifndef VISION_TASK_H
#define VISION_TASK_H

#include "board.h"
#include "SerialPort.h"
#include "crc.h"
#include "TimeMatch.h"


#define VIS_RECV_BUF_LEN 14//32ros 31old
#define VIS_SEND_BUF_LEN 19//28ros 34old
#define VIS_OFFLINE_TIM 1000000
//#define VIS_RECV_BUF_LEN 12
//#define VIS_SEND_BUF_LEN 12
#pragma pack(1)

typedef enum
{
	r,
	g,
	b
}vis_color;

typedef enum
{
	bin,
	circle,
	follow_line,
	color
}vis_mod;
#define RED_CMD 0
#define GREEN_CMD 1
#define BLUE_CMD 2

#define BIN_CODE 0
#define CIRCLE_FIND 1
#define FOLLOW_LINE 2
#define COLOR_MOD 3


typedef union
{
    uint8_t data[VIS_SEND_BUF_LEN];
    struct
    {
        uint8_t header;//0x03
		uint8_t header2;//0xfa
		uint8_t vx[2];
		uint8_t vy[2];
		uint8_t ax[2];
		uint8_t ay[2];
		uint8_t yaw[2];
		uint8_t timestamp[5];
		uint16_t crc;
		
    }vision_send_struct;

} vision_send_data;

typedef union
{
    uint8_t data[VIS_RECV_BUF_LEN];
    struct
    {
        uint8_t header;//0x03
		uint8_t header2;//0xfa
		uint8_t vx[2];
		uint8_t vy[2];
		uint8_t yaw[2];
		uint8_t yaw_gyro[3];
		uint8_t global;
		uint16_t crc;
    }vision_recv_struct;

} vision_recv_data;

#pragma pack()

/**
* @struct  _vec2f
* @brief 二维float向量结构体
*/
typedef struct _vec2f
{
	float data[2];
} vec2f;


void vision_dat_recv_task(void const* argument);
extern uint8_t vis_recv_buf[VIS_RECV_BUF_LEN];

extern SerialPort::SerialPort_Config vision_port_config;

class vision_port : public SerialPort
{
public:
    
    vision_recv_data vis_recv_dat;
	vision_send_data vis_send_dat;
	float last_rx_time;
    float rx_freq;
	float last_tx_time;
    float tx_freq;
	uint8_t vis_online = 0;
public:
    vision_port() : SerialPort(
	{921600,&huart10,vis_recv_buf,
    vis_send_dat.data,VIS_RECV_BUF_LEN,
	VIS_SEND_BUF_LEN,{0,0,0}}
	, vision_dat_recv_task)
	{
		
		this->serialPort_uartId = USBID_IN_FEATURE_LIST;			
	};
    void SerialPort_Handler(uint8_t* data, uint16_t len) override;
	void SerialPort_Send() override;
	int16_t vx_tmp, vy_tmp, yaw_tmp;
	int32_t yaw_gyro_tmp;
	float vis_unpack_tim;
	float fixed_time = 0;
	float imu_tim;
	float tim_err;
	float handle_tim;
	float vis_send_yaw;
	float vis_send_pit;
	float vis_send_roll;
	
	
	void vis_online_check();
};

extern vision_port board_vision;
extern TimeSimultaneity vis_time_match;

#endif

