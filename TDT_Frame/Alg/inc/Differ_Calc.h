#ifndef _DIFFER_CALC_H
#define _DIFFER_CALC_H


#include "board.h"
#include "filter.h"


class differ
{
public:
	float last_time;
	float last_dat;
	float max_result;
	float now_dat;
	float differ_tim;
	float result = 0;
	float r;
	
	/// @brief Constructor of the differ class.
	/// @param r_ The weighting factor used in the calculation of the current data. It controls the influence of the new input data and the previous data.
	/// @param max_result_ The maximum absolute value that the calculated result can reach. It is used to limit the range of the final differential result.
	differ(float r_, float max_result_) : 
	max_result(max_result_), r(r_)
	{
		this->calc(0);
	}



	float calc(float dat);
	
};


#endif
