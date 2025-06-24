#include "Differ_Calc.h"


/// @brief Calculate the differential result based on the input data.
/// @param dat value to be differentiated
/// @return the result
float differ::calc(float dat)
{
    
	now_dat = dat;
    // differ_tim = sysTimer_getTimeS() - this->last_time;
    // this->last_time = sysTimer_getTimeS();

    // if (differ_tim == 0)
    // {
    //     differ_tim = 1;
    // }


    // this->result = (now_dat - this->last_dat)/differ_tim;
    // this->last_dat = now_dat;

    
    differ_tim = sysTimer_getTimeS() - this->last_time;
    this->last_time = sysTimer_getTimeS();

    if (differ_tim == 0)
    {
        differ_tim = 1;
    }

    float tmp_result = (now_dat - this->last_dat)/differ_tim;

    this->result = r*tmp_result + (1 - r)*this->result;
    this->last_dat = now_dat;

    LIMIT_MIN_MAX(this->result, -max_result, max_result);
    return this->result;
}