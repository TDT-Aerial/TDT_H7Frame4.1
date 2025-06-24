#include "StaticPathPlan.h"


/**
 * @brief: 构造函数
 * @param: 初始状态
 * @param: 终止状态
 * @param: 规划时长
*/
SPP::SPP(MotionState _state_s, MotionState _state_e, float _tim_len)
{
    
    state_e = _state_e;
    state_s = _state_s;
    tim_len = _tim_len;

    float x_0 = state_s.x;
    float x = state_e.x;
    float v_0 = state_s.v;
    float v = state_e.v;
    float t = (float)tim_len;

    d = x_0;
	c = v_0;
	a = (2*(x_0 - x + t*v_0))/pow(t,3) + (v - v_0)/pow(t,2);
	b = - (3*(x_0 - x + t*v_0))/pow(t,2) - (v - v_0)/t;  
}
/**
 * @brief: 构造函数
 * @param: 初始状态
 * @param: 终止状态。nm/,
 * @param: 最大加速度
*/
//SPP::SPP(MotionState _state_s, MotionState _state_e, float max_acc) : NM_Equation(10, 0.01*max_acc, 0.01)
//{
//    
//    state_e = _state_e;
//    state_s = _state_s;
//    //tim_len = _tim_len;
//    tim_len = this->Solve(max_acc, 0);
//    float x_0 = state_s.x;
//    float x = state_e.x;
//    float v_0 = state_s.v;
//    float v = state_e.v;
//    float t = (float)tim_len;

//    d = x_0;
//	c = v_0;
//	a = (2*(x_0 - x + t*v_0))/pow(t,3) + (v - v_0)/pow(t,2);
//	b = - (3*(x_0 - x + t*v_0))/pow(t,2) - (v - v_0)/t;  
//}

float SPP::max_acc(float tim)
{
    float x_0 = state_s.x;
    float x = state_e.x;
    float v_0 = state_s.v;
    float v = state_e.v;
    float t = tim;

    d = x_0;
	c = v_0;
	a = (2*(x_0 - x + t*v_0))/pow(t,3) + (v - v_0)/pow(t,2);
	b = - (3*(x_0 - x + t*v_0))/pow(t,2) - (v - v_0)/t;  

    float a1 = 2*b;
    float a2 = 6*a*t + 2*b;
    if (abs(a1) > abs(a2))
    {
        return abs(a1);
    }
    return abs(a2);
    
}

//double SPP::equationFunc(double x)
//{
//    return max_acc(x);
//}
void SPP::reset(MotionState _state_s, MotionState _state_e, float _tim_len)
{
	now_state_ = _state_e;
    state_e = _state_e;
    state_s = _state_s;
    tim_len = (_tim_len<=0)?1:_tim_len;

    float x_0 = state_s.x;
    float x = state_e.x;
    float v_0 = state_s.v;
    float v = state_e.v;
    float t = (float)tim_len;

    d = x_0;
	c = v_0;
	a = (2*(x_0 - x + t*v_0))/pow(t,3) + (v - v_0)/pow(t,2);
	b = - (3*(x_0 - x + t*v_0))/pow(t,2) - (v - v_0)/t;    
}
//void SPP::reset(MotionState _state_s, MotionState _state_e, float max_acc)
//{
//    state_e = _state_e;
//    state_s = _state_s;
//    tim_len = this->Solve(max_acc, 0);
//    
//    float x_0 = state_s.x;
//    float x = state_e.x;
//    float v_0 = state_s.v;
//    float v = state_e.v;
//    float t = (float)tim_len;

//    d = x_0;
//	c = v_0;
//	a = (2*(x_0 - x + t*v_0))/pow(t,3) + (v - v_0)/pow(t,2);
//	b = - (3*(x_0 - x + t*v_0))/pow(t,2) - (v - v_0)/t;    
//}
MotionState SPP::now_state(float tim)
{
	if (0 < tim && tim < tim_len)
	{
		float t = tim;
		MotionState tmpState;
		tmpState.x = a*pow(t,3) + b*pow(t,2) + c*t + d;
		tmpState.v = 3*a*pow(t,2) + 2*b*t + c;
		now_state_ = tmpState;
		return tmpState;
	}
	if (tim < 0)
	{
		return state_s;
	}
	if (tim > tim_len)
	{
		return state_e;
	}
	return now_state_;
}