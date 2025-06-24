#ifndef _JC_BLDC_DRV_H
#define _JC_BLDC_DRV_H

#include "CAN_Motor.h"
#include "JC_BLDC_Drv_Reg.h"
#include "frame_can.h"
#include "HashTable.h"


#define JC_INFO_NUM 6

typedef enum
{
	rd_vol,
	rd_cur,
	rd_spd,
	rd_ang,
	rd_d_temp,
	rd_m_temp
}JC_Motor_Get_Info_Step;



typedef struct
{
	float voltage;
	float current;
	float speed;//rpm
	float angle_f;
	float drv_temp;
	float m_temp;
}JC_Motor_Info;

typedef enum class JC_Ctrl_Mod_ : int16_t
{
	tourque,
	speed,
	pos_pathPlan,
	pos_filter,
	pos_dir
}JC_Ctrl_Mod;

typedef enum class cmd_word_ : uint8_t
{
	single_reg = 0x4b,
	double_reg = 0x43,
	single_cmd = 0x2b,
	double_cmd = 0x23,
	cmd_ok = 0x60,
	trans_err = 0x80

}cmd_word;

typedef enum class _JC_Op_Sta : uint8_t
{
	wait,
	ok,
	err
}JC_Op_Sta;

typedef union
{
	uint8_t data[8];
	struct 
	{
		cmd_word cmd_w;
		uint8_t reg_h;
		uint8_t reg_l;
		uint8_t zero;
		uint8_t dat[4];
	}JC_Msg_Str;
	
}JC_Msg;


class JC_Drv : public CAN_Motor
{
private:
	uint32_t tx_id;
	JC_Motor_Get_Info_Step info_indx; 
	JC_Msg tmp_msg_rx;
	JC_Msg tmp_msg_tx;

	uint8_t reg_addr_required;
	int16_t* single_reg_dat;
	int32_t* double_reg_dat;
	JC_Op_Sta jc_rd_sta;
	JC_Op_Sta jc_wr_sta;

	int16_t JC_Spd_Kp = 0;
	int16_t JC_Spd_Ki = 0;
	int16_t JC_Pos_Kp = 0;
	
	float now_target_spd;
	float now_target_ang;
	void get_info();
	void vol_read();
	void cur_read();
	void spd_read();
	void pos_read();
	void drv_temp_read();
	void m_temp_read();
	void default_read();
public:
	JC_Ctrl_Mod ctrl_mod;
	JC_Ctrl_Mod local_ctrl_mod;
	JC_Motor_Info canInfo;
	uint8_t use_local_controller = 0;

	JC_Drv(CAN_Port port_, uint8_t id_);

	
	
	void read_singleReg(const uint8_t reg_addr, int16_t* local_ptr);
	void read_doubleReg(const uint8_t reg_L_addr, int32_t* local_ptr);

	void JC_GET_CTRL_MOD()
	{
		this->read_singleReg(REG_CONTROL_MODE, (int16_t*)&this->ctrl_mod);
	}
	void JC_GET_SPD_KP()
	{
		this->read_singleReg(REG_SPEED_KP, (int16_t*)&this->JC_Spd_Kp);
	}
	void JC_GET_SPD_KI()
	{
		this->read_singleReg(REG_SPEED_KI, (int16_t*)&this->JC_Spd_Ki);
	}
	void JC_GET_POS_KP()
	{
		this->read_singleReg(REG_POSITION_KP, (int16_t*)&this->JC_Pos_Kp);
	}
	void write_singleReg(const uint8_t reg_addr, int16_t data);
	void write_doubleReg(const uint8_t reg_L_addr, int32_t data);
	
	
	
	void setMode(JC_Ctrl_Mod_ mod_);
	void setCurrent(float current_) override;
	void setSpeed(float speed) override;
	void setPosition(float ang) override;

	void setPosKp(float kp)
	{
		int16_t tmp = (int16_t)(kp*10);
		
		if (this->JC_Pos_Kp != tmp)
		{
			this->JC_GET_POS_KP();
			this->write_singleReg(REG_POSITION_KP, tmp);
		}
	}
	void setSpdKp(float kp)
	{
		int16_t tmp = (int16_t)(kp*1000);
		
		if (this->JC_Spd_Kp != tmp)
		{
			this->JC_GET_SPD_KP();
			this->write_singleReg(REG_SPEED_KP, tmp);
		}
	}
	void setSpdKi(float ki)
	{
		int16_t tmp = (int16_t)(ki*1000);
		
		if (this->JC_Spd_Kp != tmp)
		{
			this->JC_GET_SPD_KI();
			this->write_singleReg(REG_SPEED_KI, tmp);
		}
	}
	void calc(uint8_t* data) override;
	void offline_handler() override;
	void update() override;
	void deforceExcute() override;

	
	
};



#endif

