#include "AdvancedPID_Controller.h"

float Advanced_PID::ki_calc()
{
    uint8_t id = now_ParamIndex[1];

    if (this->adIntegralParam == NULL)
    {
        this->i_err += 0.5 * (this->err + this->last_err) * this->d_t_s;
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
                return 0;
            }
            else
            {
                this->i_err += 0.5 * (this->err + this->last_err) * this->d_t_s * vIntegralFactor;
                this->ki_out = this->ki * this->i_err;
                return this->ki_out;
            }
        }
        else
        {
        
            this->i_err += 0.5 * (this->err + this->last_err) * this->d_t_s * vIntegralFactor;
            this->ki_out = this->ki * this->i_err;
            return this->ki_out;
            
        }
    }
}

float Advanced_PID::kd_calc()
{
    uint8_t id = now_ParamIndex[2];
    if (this->adDifferParam == NULL)
    {
        this->d_err = (this->err - this->last_err)/this->d_t_s;
        this->kd_out = this->kd *this->d_err;
        this->last_err = this->err;
        
    }
    else
    {
        float tmp_d_err;
        if (this->adDifferParam->differInAdvance)
        {
            tmp_d_err = (*this->fb_value - this->last_fdValue) / this->d_t_s;
            this->last_fdValue = *this->fb_value;
        }
        else
        {
            tmp_d_err = (this->err - this->last_err) / this->d_t_s;
            this->last_err = this->err;
            

        }
        this->d_err = (1 - this->adDifferParam->DLPFIndex) * tmp_d_err+ this->adDifferParam->DLPFIndex*this->last_d_err;
        this->last_d_err = this->d_err;
        this->kd_out = this->kd*this->d_err;
        
    }
    return this->kd_out;
}

float Advanced_PID::Calc(float target_)
{
    this->target = target_;
    this->err = this->target - *this->fb_value;

    this->now_t = sysTimer_getTimeS();
    this->d_t_s = this->now_t - this->last_sys_time_s;
    this->last_sys_time_s = this->now_t;

    float tmp_result = this->ki_calc() + this->kp_calc() + this->kd_calc();
    tmp_result += this->ff_value[this->now_ParamIndex[3]];
    this->result = LIMIT_MIN_MAX(tmp_result, -this->result_max, this->result_max);

    return this->result;
}