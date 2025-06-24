#ifndef _SBUS_H
#define _SBUS_H

#include "board.h"
#include "RTOS_Task.h"

void RC_HandleTask(const void *agument);

class RC : public RTOS_Task
{
private:
	inline float my_deathzoom_sbus(float xx, float zoom = SBUS_DEATH_ZOOM);
	uint16_t sbus_msg_num = 0;
	uint16_t dbus_msg_num = 0;

public:
	static uint8_t rx_buff[BUFF_SIZE]; // SBUS接收缓存区

	typedef enum
	{
		dbus,
		sbus
	} ctrl_mod;
	typedef enum
	{
		Lost = 0,
		Up = 1,
		Mid = 3,
		Down = 2
	} SWPos;
	typedef struct
	{
		uint16_t online;
		ctrl_mod ctrlMod;

		struct
		{
			int16_t ch[13];
		} rc;
		struct
		{
			int16_t ele;
			int16_t ail;
			int16_t thr;
			int16_t rud;
		} main_channels;
		// datas in sbus mode
		struct
		{
			/* STICK VALUE */
			SWPos SWA;
			SWPos SWB;
			SWPos SWC;
			SWPos SWD;
		} sbus_joy;
		struct 
		{
			float x;
			float y;
		}mouse;
		struct
		{
			/* VAR VALUE */
			uint16_t a;
			uint16_t b;
		} sbus_var;
		// datas in dbus mode
		union
		{
			uint16_t keyValue;

			struct
			{
				uint16_t W : 1;		///< 0x0001
				uint16_t S : 1;		///< 0x0002
				uint16_t A : 1;		///< 0x0004
				uint16_t D : 1;		///< 0x0008
				uint16_t SHIFT : 1; ///< 0x0010
				uint16_t CTRL : 1;	///< 0x0020
				uint16_t Q : 1;		///< 0x0040
				uint16_t E : 1;		///< 0x0080
				uint16_t R : 1;		///< 0x0100
				uint16_t F : 1;		///< 0x0200
				uint16_t G : 1;		///< 0x0400
				uint16_t Z : 1;		///< 0x0800
				uint16_t X : 1;		///< 0x1000
				uint16_t C : 1;		///< 0x2000
				uint16_t V : 1;		///< 0x4000
				uint16_t B : 1;		///< 0x8000
			} dbus_key;
		};

		struct
		{
			SWPos SW1;
			SWPos SW2;

		} dbus_joy;
		int32_t wheelCode;
		uint8_t left_jump;
		uint8_t Right_jump;

	} remoter_t;
	remoter_t remoter;

	uint32_t sbus_task_buf[512];
	// RC() : RTOS_Task(RC_HandleTask, osPriorityHigh, 512,  sbus_task_buf)
	RC() : RTOS_Task(RC_HandleTask, osPriorityHigh, SBUS_TASK_BUF_SIZE) {

		   };

public:
	float last_recv_time;
	float freq;
	uint8_t protocol_judg(uint8_t *buf);
	void rc_init();
	void dbus_frame_parse(uint8_t *buf);
	void sbus_frame_parse(uint8_t *buf);
	void remoter_online_check();
};

extern RC board_rc;
#endif
