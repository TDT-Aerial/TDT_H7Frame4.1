#ifndef VISION_TASK_H
#define VISION_TASK_H

#include "board.h"
#include "SerialPort.h"
#include "crc.h"
#include "TimeMatch.h"


//#define VIS_RECV_BUF_LEN 31
//#define VIS_SEND_BUF_LEN 26
#define VIS_RECV_BUF_LEN 12
#define VIS_SEND_BUF_LEN 12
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
		uint8_t frameHeader;
		//uint8_t mode;
		vis_mod mode : 8;
		uint8_t order_1;
		uint8_t order_2;
		vis_color color : 8; //r 0 g 1 b 2
		float x;
		float y;
	}vision_send_struct;
	
}vision_send_data;

typedef union
{
	uint8_t data[VIS_RECV_BUF_LEN];
	struct
	{
		//uint8_t frameHeader;
		//uint8_t mode;
		vis_mod mode : 8;
		uint8_t order_1;
		uint8_t order_2;
		vis_color color : 8; //r 0 g 1 b 2
		float x;
		float y;
	}vision_recv_struct;
	
}vision_recv_data;
//typedef union
//{
//    uint8_t data[VIS_SEND_BUF_LEN];
//    struct
//    {
//        uint8_t frameHeader;           // 0xA5
//                                       //  float yaw;               // 单位: 度
//                                       //  float pitch;             // 单位: 度
//                                       //  double sendTime;            // 发送信息时的时间
//        float gimbalTimeStamp[3];      ///< 陀螺仪数据
//        uint8_t enemyColor : 2;        // 0--Blue   1--error   2--Red
//        uint8_t energyBeatMode : 2;    // 0--非打符模式   1--打符模式     2--反符模式
//        uint8_t buildingShootMode : 1; // 0--非建筑击打模式    1--建筑击打模式
//        uint8_t lockCommand : 1;       // 0->1 操作手权限，击打离准心最近的机器人
//        /*****************************
//         * 兵种自定义串口区
//         ******************************/

//        uint8_t spinCommand : 1; // 是否是自转目标

//#ifdef SENTRY_CODE
//        uint8_t changeSpeed : 1;
//        uint8_t firegun : 1;
//        uint8_t beatEngineer : 1;
//        int16_t position;
//        float positionRecvTime;
//        float encoderYaw;
//        float recvSpeed;
//        float encoderPitch;
//        uint16_t ringHighlandRobot;
//#endif
//#ifdef MINI_HERO
//        uint8_t lob_where;
//#endif
//        /*******************************/
//        uint8_t sentryCommand : 1; // 哨兵击打模式 0
//        uint8_t sniper_cmd : 1;
//        uint8_t buff_type : 1; // 0
//#ifdef DOUBLE_GUN
//        uint8_t leftGun : 1;
//        uint8_t rightGun : 1;
//#endif
//        float nominalBulletSpeed; // 标称弹速，即裁判系统限制的最高弹速
//        float bulletSpeed;        // 实际弹速，即上一次发射的弹速
//        int8_t offset;            // 1是pitch,2是yaw
//        uint16_t CRC16CheckSum;
//    }vision_send_struct;

//} vision_send_data;

//typedef union
//{
//    uint8_t data[VIS_RECV_BUF_LEN];
//    struct
//    {
//        uint8_t frameHeader; // 0xA5
//        double recvTime;     // 单位:s

//        float yaw;                 // 单位: 度 绝对yaw
//        float pitch;               // 单位: 度 绝对pitch
//        float distance;        // 预测目的距离，单位：cm
//        float predict_point_angle; //
//        uint8_t objID : 4;         // 操作手UI.发送击打目标
//        uint8_t no_Obj : 1;        // boolean
//        uint8_t beat : 1;          // boolean
//        uint8_t is_lock_axis : 1;
//        uint8_t unLimitedFireTime : 6;
//        uint8_t objSpining : 1;
//        uint8_t IsEnergyMode : 1;  // boolean
//        uint8_t clearInterval : 1; // 大符扇叶切换的时候清空开火间隔
//#ifdef DOUBLE_GUN
//        uint8_t bothGun : 1; // 大装甲板
//#endif

//        //        float pixel_X[3]={0,0,0};          //图传相机x坐标
//        //        float pixel_Y[3]={0,0,0};          //图传相机y坐标
//        //        float armorRadius[3]={0,0,0};
//        //        int pixelInPlayerNum=0;        //装甲板中心点

//        /*****************************
//         * 兵种自定义串口区
//         ******************************/
//#ifdef SENTRY_CODE
//        uint8_t enemyChosenType;
//        uint8_t farDistance : 1;
//        uint8_t tooFarDistance : 1;
//#endif
//        int8_t newPitchOffset;
//        int8_t newYawOffset;
//        /*******************************/
//        uint16_t CRC16CheckSum;
//    }vision_recv_struct;

//} vision_recv_data;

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
private:
    
    vision_recv_data vis_recv_dat;
	vision_send_data vis_send_dat;
	

public:
    vision_port() : SerialPort(
	{460800,&huart1,vis_recv_buf,
    vis_send_dat.data,VIS_RECV_BUF_LEN,
	VIS_SEND_BUF_LEN,{0,0,0}}
	, vision_dat_recv_task)
	{
		
		this->serialPort_uartId = USBID_IN_FEATURE_LIST;			
	};
    void SerialPort_Handler(uint8_t* data, uint8_t len) override;
	void SerialPort_Send() override;
};

extern vision_port board_vision;
extern TimeSimultaneity vis_time_match;

#endif

