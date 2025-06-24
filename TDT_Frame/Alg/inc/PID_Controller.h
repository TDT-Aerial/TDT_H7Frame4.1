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

	uint8_t reversed_output = 0;
	

	PID_Ctrl(){};
	PID_Ctrl(float *fd_value_ptr) : Controller(fd_value_ptr){};
	PID_Ctrl(float kp_, float ki_, float kd_, float i_max_, float result_max_, float *fd_value_ptr);
	void reset() override;
	void factor_set(float kp_, float ki_, float kd_, float i_max_, float result_max_)
	{
		kp = kp_;
		ki = ki_;
		kd = kd_;
		i_max = i_max_;
		result_max = result_max_;
	}
	void factor_set(float kp_, float ki_, float kd_)
	{
		kp = kp_;
		ki = ki_;
		kd = kd_;
		
	}
	
	
	float kp_calc();
	float ki_calc();
	float kd_calc();
	
	float now_fb;
	float Calc(float target_) override;
};


#endif
