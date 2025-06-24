#include "AdvancedPID_Controller.h"

float Advanced_PID::ad_ki_calc()
{
    uint8_t id = now_ParamIndex[1];

    if (this->adIntegralNum == 0)
    {
        this->i_err += 0.5 * (this->err + this->last_err) * this->d_t_s;
		this->i_err = LIMIT_MIN_MAX(this->i_err, -i_max, i_max);
        this->ki_out = this->ki * this->i_err;
        return this->ki_out;
    }
    else
    {
        float vIntegralFactor = 1;
        if (this->adIntegralParam[id].VIntegralIndex > 0)
            vIntegralFactor = LIMIT(1 - err / this->adIntegralParam[id].VIntegralIndex, 0, 1);

        if (this->adIntegralParam[id].integralSepThre > 0)
        {
            if (ABS(this->err) > this->adIntegralParam[id].integralSepThre)
            {
                this->i_err = 0;
                if (this->adIntegralParam[id].integralSepAmpKp > 0)
                {
                    this->err *= ABS(this->err) / this->adIntegralParam[id].integralSepThre * this->adIntegralParam[id].integralSepAmpKp;
                }
                this->i_err = LIMIT_MIN_MAX(this->i_err, -i_max, i_max);
                return 0;
            }
            else
            {
                this->i_err += 0.5 * (this->err + this->last_err) * this->d_t_s * vIntegralFactor;
                this->i_err = LIMIT_MIN_MAX(this->i_err, -i_max, i_max);
                this->ki_out = this->ki * this->i_err;
                return this->ki_out;
            }
        }
        else
        {
        
            this->i_err += 0.5 * (this->err + this->last_err) * this->d_t_s * vIntegralFactor;
            this->i_err = LIMIT_MIN_MAX(this->i_err, -i_max, i_max);
            this->ki_out = this->ki * this->i_err;
            return this->ki_out;
            
        }
    }
}

float Advanced_PID::ad_kd_calc()
{
	
    uint8_t id = now_ParamIndex[2];
	if (this->d_t_s > 0.001)
	{
		if (this->adDifferNum == 0)
		{
			this->d_err = (this->err - this->last_err)/this->d_t_s;
			this->kd_out = this->kd *this->d_err;
			
			
		}
		else
		{
			float tmp_d_err;
			if (this->adDifferParam[id].differInAdvance)
			{
				tmp_d_err = (-*this->fb_value + this->last_fdValue) / this->d_t_s;
				
			}
			else
			{
				tmp_d_err = (this->err - this->last_err) / this->d_t_s;
				
				

			}
			//LIMIT_MIN_MAX(tmp_d_err, this->last_d_err - this->adDifferParam[id].max_dd, this->last_d_err + this->adDifferParam[id].max_dd);
			this->d_err = (1 - this->adDifferParam[id].DLPFIndex) * tmp_d_err+ this->adDifferParam[id].DLPFIndex*this->last_d_err;
			this->kd_out = this->kd*this->d_err;
			
		}
	}
	else
	{
		kd_out = 0;
	}
    return this->kd_out;
}

float Advanced_PID::Calc(float target_)
{
	uint8_t id = this->now_ParamIndex[0];
	this->now_fb = *this->fb_value;
	this->factor_set(this->basePidParam[id].kp,
					 this->basePidParam[id].ki,
					 this->basePidParam[id].kd,
					 this->basePidParam[id].i_max,
					 this->basePidParam[id].result_max);
    this->target = target_;
    this->err = this->target - *this->fb_value;

    this->now_t = sysTimer_getTimeS();
    this->d_t_s = this->now_t - this->last_sys_time_s;
    this->last_sys_time_s = this->now_t;

    float tmp_result = this->ad_ki_calc() + this->kp_calc() + this->ad_kd_calc();
	if (this->ff_value != NULL)
		tmp_result += this->ff_value[this->now_ParamIndex[3]];
	
	
    tmp_result = LIMIT_MIN_MAX(tmp_result, -this->result_max, this->result_max);
	this->result = reversed_output?-tmp_result:tmp_result;
	this->last_err = this->err;
	this->last_fdValue = *this->fb_value;
	this->last_d_err = this->d_err;
	return this->result;
}