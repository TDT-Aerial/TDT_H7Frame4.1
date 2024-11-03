#ifndef _NEWTONMETHOD_H
#define _NEWTONMETHOD_H

#include "board.h"
#include "math.h"
class NM_Equation
{
public:
    double solve, dest, h;
    uint16_t maxTime;    //最大迭代次数
    double maxDifference;  //最大容忍误差
    uint8_t Solvable;   //是否可解
	NM_Equation(){};
    NM_Equation(uint16_t _maxTime, double _maxDifference, double _h) : maxDifference(_maxDifference), maxTime(_maxTime), h(_h){};
    virtual double equationFunc(double x){return x;};    //可重写，方程函数表达式
    double Solve(double _dest, double x0);
};



#endif
