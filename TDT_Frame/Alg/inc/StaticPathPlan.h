#ifndef _STATICPATHPLAN_H
#define _STATICPATHPLAN_H

#include "board.h"
#include "DynamicPathPlan.h"
#include "NewtonMethod.h"

class SPP
{
private:
//    virtual double equationFunc(double x) override;

public:
    float tim_len;   //路径规划时长，单位ms
    MotionState state_s;
    MotionState state_e;
	MotionState now_state_;
    float a, b, c, d;
    
    SPP(){};
    SPP(MotionState _state_s, MotionState _state_e, float _tim_len);
    float max_acc(float tim);
    void reset(MotionState _state_s, MotionState _state_e, float _tim_len);
    MotionState now_state(float tim);

    
};



#endif
