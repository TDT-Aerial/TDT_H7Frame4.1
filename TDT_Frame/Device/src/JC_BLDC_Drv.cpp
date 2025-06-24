#include "JC_BLDC_Drv.h"


const uint8_t JC_GET_INFO_CMD[6][8] =
{
	{0x4B,0x00,0x04,0x00,0x00,0x00,0x00,0x00},
	{0x4B,0x00,0x05,0x00,0x00,0x00,0x00,0x00},
	{0x43,0x00,0x06,0x00,0x00,0x00,0x00,0x00},
	{0x43,0x00,0x08,0x00,0x00,0x00,0x00,0x00},
	{0x4B,0x00,0x0A,0x00,0x00,0x00,0x00,0x00},
	{0x4B,0x00,0x0B,0x00,0x00,0x00,0x00,0x00},
};
JC_Drv::JC_Drv(CAN_Port port_, uint8_t id_) : CAN_Motor(port_, id_ + 0x580)
{
	tx_id = id_ + 0x600;
}

void JC_Drv::get_info()
{
	
	if (canPort == CAN1)
		canTx((uint8_t*)JC_GET_INFO_CMD[this->info_indx], &hfdcan1, tx_id);
	if (canPort == CAN2)
		canTx((uint8_t*)JC_GET_INFO_CMD[this->info_indx], &hfdcan2, tx_id);
	if (canPort == CAN3)
		canTx((uint8_t*)JC_GET_INFO_CMD[this->info_indx], &hfdcan3, tx_id);

	
	this->info_indx = (JC_Motor_Get_Info_Step)(((uint8_t)this->info_indx + 1) % JC_INFO_NUM);
}

void JC_Drv::calc(uint8_t *data)
{
	memcpy(this->tmp_msg_rx.data, data, 8);
	switch (tmp_msg_rx.JC_Msg_Str.reg_l)
	{
	case REG_POWER_VOLTAGE:
		this->vol_read();
		break;
	case REG_BUS_CURRENT:
		this->cur_read();
		break;
	case REG_REAL_TIME_SPEED_H:
		this->spd_read();
		break;
	case REG_REAL_TIME_POSITION_H:
		this->pos_read();
		break;
	case REG_DRIVER_TEMPERATURE:
		this->drv_temp_read();
		break;
	case REG_MOTOR_TEMPERATURE:
		this->m_temp_read();
		break;
	default:
		this->default_read();
		break;
	}
	get_info();
}

void JC_Drv::offline_handler()
{
	get_info();
}

void JC_Drv::vol_read()
{
	if (this->tmp_msg_rx.JC_Msg_Str.zero == 0)
	{
		int16_t tmp = (this->tmp_msg_rx.JC_Msg_Str.dat[0] << 8) | this->tmp_msg_rx.JC_Msg_Str.dat[1];
		this->canInfo.voltage = (float)tmp/10;
	}
}

void JC_Drv::cur_read()
{
	if (this->tmp_msg_rx.JC_Msg_Str.zero == 0)
	{
		int16_t tmp = (this->tmp_msg_rx.JC_Msg_Str.dat[0] << 8) | this->tmp_msg_rx.JC_Msg_Str.dat[1];
		this->canInfo.current = (float)tmp/100;
		
		
	}
}

void JC_Drv::spd_read()
{
	if (this->tmp_msg_rx.JC_Msg_Str.zero == 0)
	{
		int32_t tmp = (this->tmp_msg_rx.JC_Msg_Str.dat[0] << 24) | (this->tmp_msg_rx.JC_Msg_Str.dat[1] << 16) | (this->tmp_msg_rx.JC_Msg_Str.dat[2] << 8) | this->tmp_msg_rx.JC_Msg_Str.dat[3];
		this->canInfo.speed = (float)tmp/100;
		
		if (this->use_local_controller == 1)
		{
			if (this->local_ctrl_mod == JC_Ctrl_Mod_::pos_dir)
			{
				this->speedController->Calc(this->now_target_spd);
				this->setCurrent(this->speedController->result);
			}
		}
	}
}

void JC_Drv::pos_read()
{
	if (this->tmp_msg_rx.JC_Msg_Str.zero == 0)
	{
		int32_t tmp = (this->tmp_msg_rx.JC_Msg_Str.dat[0] << 24) | (this->tmp_msg_rx.JC_Msg_Str.dat[1] << 16) | (this->tmp_msg_rx.JC_Msg_Str.dat[2] << 8) | this->tmp_msg_rx.JC_Msg_Str.dat[3];
		this->canInfo.angle_f = (float)tmp/100;
		
		if (this->use_local_controller == 1)
		{
			if (this->local_ctrl_mod != JC_Ctrl_Mod_::tourque)
			{
				this->angleController->Calc(this->now_target_ang);
				this->now_target_spd = this->angleController->result;
//		this->setSpeed(this->angleController->result);
			}
		}
	}
}

void JC_Drv::drv_temp_read()
{
	if (this->tmp_msg_rx.JC_Msg_Str.zero == 0)
	{
		int16_t tmp = (this->tmp_msg_rx.JC_Msg_Str.dat[0] << 8) | this->tmp_msg_rx.JC_Msg_Str.dat[1];
		this->canInfo.drv_temp = (float)tmp/10;
	}
}

void JC_Drv::m_temp_read()
{
	if (this->tmp_msg_rx.JC_Msg_Str.zero == 0)
	{
		int16_t tmp = (this->tmp_msg_rx.JC_Msg_Str.dat[0] << 8) | this->tmp_msg_rx.JC_Msg_Str.dat[1];
		this->canInfo.m_temp = (float)tmp/10;
	}
}


void JC_Drv::update()
{
	if (canPort == CAN1)
		canTx(tmp_msg_tx.data, &hfdcan1, tx_id);
	if (canPort == CAN2)
		canTx(tmp_msg_tx.data, &hfdcan2, tx_id);
	if (canPort == CAN3)
		canTx(tmp_msg_tx.data, &hfdcan3, tx_id);
}

void JC_Drv::setCurrent(float current_)
{
	
	
	if (this->use_local_controller == 0)
	{
		this->local_ctrl_mod = JC_Ctrl_Mod_::tourque;
	}
	
	this->tmp_msg_tx.JC_Msg_Str.cmd_w = cmd_word_::single_cmd;
	this->tmp_msg_tx.JC_Msg_Str.reg_h = 0;
	this->tmp_msg_tx.JC_Msg_Str.reg_l = REG_SET_TORQUE;
	this->tmp_msg_tx.JC_Msg_Str.zero = 0;
	int16_t tmp = (int16_t)(current_ * 100);
	this->tmp_msg_tx.JC_Msg_Str.dat[0] = tmp>>8;
	this->tmp_msg_tx.JC_Msg_Str.dat[1] = tmp & 0xFF;
}


void JC_Drv::setSpeed(float speed)
{
	if (this->use_local_controller == 0 || this->speedController == NULL)
	{
		this->setMode(JC_Ctrl_Mod_::speed);
		int32_t tmp = (int16_t)(speed*100);
		this->write_doubleReg(REG_SET_SPEED_H, tmp);
	}
	else
	{
		this->local_ctrl_mod = JC_Ctrl_Mod_::speed;
		this->now_target_spd = speed;
//		this->speedController->Calc(speed);
//		this->setCurrent(this->speedController->result);
	}
}

void JC_Drv::setPosition(float ang)
{
	if (this->use_local_controller == 0 || this->angleController == NULL)
	{
		this->setMode(JC_Ctrl_Mod_::pos_dir);
		int32_t tmp = (int16_t)(ang*100);
		this->write_doubleReg(REG_SET_ABSOLUTE_POSITION_H, tmp);
	}
	else
	{
		this->local_ctrl_mod = JC_Ctrl_Mod_::pos_dir;
		this->now_target_ang = ang;
//		this->angleController->Calc(ang);
//		this->setSpeed(this->angleController->result);
	}
}
void JC_Drv::deforceExcute()
{
	this->setCurrent(0);
	if (canPort == CAN1)
		canTx(tmp_msg_tx.data, &hfdcan1, tx_id);
	if (canPort == CAN2)
		canTx(tmp_msg_tx.data, &hfdcan2, tx_id);
	if (canPort == CAN3)
		canTx(tmp_msg_tx.data, &hfdcan3, tx_id);
	
}

void JC_Drv::read_singleReg(const uint8_t reg_addr, int16_t* local_ptr)
{
	JC_Msg tmp;
	memset(tmp.data, 0, 8);
	tmp.JC_Msg_Str.cmd_w = cmd_word_::single_reg;
	tmp.JC_Msg_Str.reg_l = reg_addr;
	tmp.JC_Msg_Str.zero = 0;

	jc_rd_sta = _JC_Op_Sta::wait;
	single_reg_dat = local_ptr;
	reg_addr_required = reg_addr;

	if (canPort == CAN1)
		canTx(tmp.data, &hfdcan1, tx_id);
	if (canPort == CAN2)
		canTx(tmp.data, &hfdcan2, tx_id);
	if (canPort == CAN3)
		canTx(tmp.data, &hfdcan3, tx_id);

	
}
void JC_Drv::read_doubleReg(const uint8_t reg_L_addr, int32_t* local_ptr)
{
	JC_Msg tmp;
	memset(tmp.data, 0, 8);
	tmp.JC_Msg_Str.cmd_w = cmd_word_::double_reg;
	tmp.JC_Msg_Str.reg_l = reg_L_addr;
	tmp.JC_Msg_Str.zero = 0;

	jc_rd_sta = _JC_Op_Sta::wait;
	double_reg_dat = local_ptr;
	reg_addr_required = reg_L_addr;

	if (canPort == CAN1)
		canTx(tmp.data, &hfdcan1, tx_id);
	if (canPort == CAN2)
		canTx(tmp.data, &hfdcan2, tx_id);
	if (canPort == CAN3)
		canTx(tmp.data, &hfdcan3, tx_id);
}

void JC_Drv::write_singleReg(const uint8_t reg_addr, int16_t data)
{
	JC_Msg tmp;
	memset(tmp.data, 0, 8);
	tmp.JC_Msg_Str.cmd_w = cmd_word_::single_cmd;
	tmp.JC_Msg_Str.reg_l = reg_addr;
	tmp.JC_Msg_Str.zero = 0;
	tmp.JC_Msg_Str.dat[0] = data>>8;
	tmp.JC_Msg_Str.dat[1] = data&0xff;


	if (canPort == CAN1)
		canTx(tmp.data, &hfdcan1, tx_id);
	if (canPort == CAN2)
		canTx(tmp.data, &hfdcan2, tx_id);
	if (canPort == CAN3)
		canTx(tmp.data, &hfdcan3, tx_id);
}
void JC_Drv::write_doubleReg(const uint8_t reg_L_addr, int32_t data)
{
	JC_Msg tmp;
	memset(tmp.data, 0, 8);
	tmp.JC_Msg_Str.cmd_w = cmd_word_::double_cmd;
	tmp.JC_Msg_Str.reg_l = reg_L_addr;
	tmp.JC_Msg_Str.zero = 0;
	tmp.JC_Msg_Str.dat[0] = (data>>24)&0xff;
	tmp.JC_Msg_Str.dat[1] = (data>>16)&0xff;
	tmp.JC_Msg_Str.dat[2] = (data>>8)&0xff;
	tmp.JC_Msg_Str.dat[3] = (data>>0)&0xff;

	if (canPort == CAN1)
		canTx(tmp.data, &hfdcan1, tx_id);
	if (canPort == CAN2)
		canTx(tmp.data, &hfdcan2, tx_id);
	if (canPort == CAN3)
		canTx(tmp.data, &hfdcan3, tx_id);

}


void JC_Drv::setMode(JC_Ctrl_Mod_ mod_)
{
	
	if (this->ctrl_mod != mod_)
	{
		this->JC_GET_CTRL_MOD();
		this->write_singleReg(REG_CONTROL_MODE, (int16_t)mod_);
	}
}



void JC_Drv::default_read()
{
	switch (tmp_msg_rx.JC_Msg_Str.cmd_w)
	{
	case cmd_word_::trans_err:
		if (tmp_msg_rx.JC_Msg_Str.reg_l != this->reg_addr_required)
		{
			this->jc_wr_sta = _JC_Op_Sta::err;
		}
		else
		{
			this->jc_rd_sta = _JC_Op_Sta::err;
		}
		break;
	case cmd_word_::cmd_ok:
		this->jc_wr_sta = _JC_Op_Sta::ok;
		break;
	case cmd_word_::single_reg:
		if (tmp_msg_rx.JC_Msg_Str.reg_l == this->reg_addr_required)
		{
			this->jc_rd_sta = _JC_Op_Sta::ok;
			*this->single_reg_dat = (this->tmp_msg_rx.JC_Msg_Str.dat[0] << 8) | this->tmp_msg_rx.JC_Msg_Str.dat[1];
		}
		break;
	case cmd_word_::double_reg:
		if (tmp_msg_rx.JC_Msg_Str.reg_l == this->reg_addr_required)
		{
			this->jc_rd_sta = _JC_Op_Sta::ok;
			*this->double_reg_dat = (this->tmp_msg_rx.JC_Msg_Str.dat[0] << 24) | (this->tmp_msg_rx.JC_Msg_Str.dat[1] << 16) | (this->tmp_msg_rx.JC_Msg_Str.dat[2] << 8) | this->tmp_msg_rx.JC_Msg_Str.dat[3];

		}
		break;
	default:
		break;
	}
	
}