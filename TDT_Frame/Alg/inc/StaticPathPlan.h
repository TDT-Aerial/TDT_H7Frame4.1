#ifndef _STATICPATHPLAN_H
#define _STATICPATHPLAN_H

#include "board.h"
#include "DynamicPathPlan.h"
#include "NewtonMethod.h"

class SPP : public NM_Equation
{
private:
    virtual double equationFunc(double x) override;

public:
    uint32_t tim_len;   //路径规划时长，单位ms
    MotionState state_s;
    MotionState state_e;

    float a, b, c, d;
    
    SPP() : NM_Equation(){};
    SPP(MotionState _state_s, MotionState _state_e, uint32_t _tim_len);
    //SPP(MotionState _state_s, MotionState _state_e, float max_acc);
    float max_acc(float tim);
    void reset(MotionState _state_s, MotionState _state_e, uint32_t _tim_len);
    //void reset(MotionState _state_s, MotionState _state_e, float max_acc);
    MotionState now_state(uint32_t tim);

    
};



#endif
