/**
 * @brief :面对动态目标点的路径规划库
 * @date :24.05.02
 * @author :杨沛璠
 * @note History:
 * 		25.05.02 首次完成
*/

#include "DynamicPathPlan.h"
#include "my_math.h"
#include "math.h"


float DynPath::pathFunc(float t)
{
	return a*pow(t,3) + b*pow(t,2) + c*t + d;
}


float DynPath::velFunc(float t)
{
	return 3*a*pow(t,2) + 2*b*t + c;
}
void DynPath::start_plan(float _totalTime, MotionState _now)
{
	if (start_state == 0)
	{
		totalTime = _totalTime;
		M_StateNow = _now;
	}
	
	
}
uint8_t DynPath::plan(float _d_t)
{
//	now_t = (float)getSysTimeUs()/1000000;
//	d_t = d_tFilter.KalmanFilter(now_t - last_t, 10, 5);
//	last_t = now_t;
	if (totalTime >= _d_t)
	{
		d_t = _d_t;
		float x_0 = M_StateNow.x;
		float x = M_StateTarget->x;
		float v_0 = M_StateNow.v;
		float v = M_StateTarget->v;
		float t = totalTime;
		
		d = x_0;
		c = v_0;
		a = (2*(x_0 - x + t*v_0))/pow(t,3) + (v - v_0)/pow(t,2);
		b = - (3*(x_0 - x + t*v_0))/pow(t,2) - (v - v_0)/t;
		
		M_StateNow.x = pathFunc(d_t);
		M_StateNow.v  = velFunc(d_t);
		totalTime -= d_t;
		
	}
	else
	{
		M_StateNow = *M_StateTarget;
		return 1;
	}
	return 0;
}


uint8_t DynPath::plan()
{
	
	if (start_state == 0)
	{
		start_state = 1;
		this->plan_Cyc.get_Cycle();
	}
	float _d_t = (float)this->plan_Cyc.get_Cycle()/1e6f;
//	now_t = (float)getSysTimeUs()/1000000;
//	d_t = d_tFilter.KalmanFilter(now_t - last_t, 10, 5);
//	last_t = now_t;
	if (totalTime >= _d_t)
	{
		d_t = _d_t;
		float x_0 = M_StateNow.x;
		float x = M_StateTarget->x;
		float v_0 = M_StateNow.v;
		float v = M_StateTarget->v;
		float t = totalTime;
		
		d = x_0;
		c = v_0;
		a = (2*(x_0 - x + t*v_0))/pow(t,3) + (v - v_0)/pow(t,2);
		b = - (3*(x_0 - x + t*v_0))/pow(t,2) - (v - v_0)/t;
		
		M_StateNow.x = pathFunc(d_t);
		M_StateNow.v  = velFunc(d_t);
		totalTime -= d_t;
		
	}
	else
	{
		M_StateNow = *M_StateTarget;
		start_state = 0;
		return 1;
	}
	return 0;
}