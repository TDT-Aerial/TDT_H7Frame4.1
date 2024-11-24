#include "PID_Controller.h"


PID_Ctrl::PID_Ctrl(float kp_, float ki_, float kd_, float i_max_, float result_max_, float *fd_value_ptr) : Controller(fd_value_ptr)
{
	this->kp = kp_;
	this->ki = ki_;
	this->kd = kd_;
	this->i_max = i_max_;
	this->result_max = result_max_;
	
	this->i_err = 0;
}

float PID_Ctrl::kp_calc()
{
	this->kp_out = kp*err;
	return this->kp_out;
}

float PID_Ctrl::ki_calc()
{
	
	this->i_err += 0.5 * (this->err + this->last_err) * this->d_t_s;
	this->ki_out = this->ki * this->i_err;
	return this->ki_out;
}

float PID_Ctrl::kd_calc()
{
	this->d_err = (this->err - this->last_err)/this->d_t_s;
	this->kd_out = this->kd *this->d_err;
	this->last_err = this->err;
	return this->kd_out;
}

float PID_Ctrl::Calc(float target_)
{
	this->target = target_;
	this->err = this->target - *this->fb_value;
	
	
	this->now_t = sysTimer_getTimeS();
	this->d_t_s = this->now_t - this->last_sys_time_s;
	this->last_sys_time_s = this->now_t;
	
	
	float tmp_result = this->kp_calc() + this->ki_calc() + this->kd_calc();
	this->result = LIMIT_MIN_MAX(tmp_result, -this->result_max, this->result_max);
	
	return this->result;
}

void PID_Ctrl::reset()
{
	this->i_err = 0;
	this->ki_out = 0;
	this->result = 0;
	this->last_sys_time_s = sysTimer_getTimeS();
}