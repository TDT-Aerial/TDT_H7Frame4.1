#ifndef _PID_CONTROLLER_H
#define _PID_CONTROLLER_H

#include "Controller.h"
#include "my_math.h"
class PID_Ctrl : public Controller
{
public:
	float kp;
	float ki;
	float kd;
	float i_max;
	float result_max;

	float err;
	float last_err;
	float d_err;
	float i_err;
	float now_t;
	float last_sys_time_s;
	float d_t_s;

	float kp_out;
	float ki_out;
	float kd_out;

	

	PID_Ctrl(){};
	PID_Ctrl(float *fd_value_ptr) : Controller(fd_value_ptr){};
	PID_Ctrl(float kp_, float ki_, float kd_, float i_max_, float result_max_, float *fd_value_ptr);
	void reset() override;
	void factor_set(float kp_, float ki_, float kd_, float i_max_, float result_max_);
	void factor_set(float kp_, float ki_, float kd_);
	
	
	virtual float kp_calc();
	virtual float ki_calc();
	virtual float kd_calc();
	
	
	float Calc(float target_) override;
};


#endif
