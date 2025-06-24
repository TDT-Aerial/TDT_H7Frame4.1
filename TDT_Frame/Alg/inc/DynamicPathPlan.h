#ifndef _DYNAMICPATHPLAN_H
#define _DYNAMICPATHPLAN_H

#include "board.h"
#include "filter.h"
typedef struct
{
	float x;
	float v;

}MotionState;

class DynPath
{
public:
	float a, b, c, d;	//三次四项式系数
	float d_t;
	float ave_v;
	float totalTime;
	uint8_t start_state = 0;

	uint64_t last_t, now_t;
	Kf d_tFilter = Kf();
	
	MotionState M_StateNow;
	MotionState* M_StateTarget;
	DynPath(MotionState* _M_StateTarget) : M_StateTarget(_M_StateTarget){};
	float pathFunc(float t);
	float velFunc(float t);
	void start_plan(float _totalTime, MotionState _now);
	uint8_t plan(float _d_t);
	uint8_t plan();
	Cycle plan_Cyc;

};


#endif
