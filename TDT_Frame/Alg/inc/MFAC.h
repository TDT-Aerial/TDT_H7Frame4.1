#ifndef _MFAC_H
#define _MFAC_H

#include "board.h"
#include "Controller.h"
#include "math.h"

class MFAC : public Controller
{
private:
    // 控制参数
    float alpha; // 自适应增益
    float beta;  // 反馈系数

    // 输入输出历史数据
    float inputHistory[2];  // 输入历史，假设一阶系统
    float outputHistory[2]; // 输出历史

    // 自适应参数
    float u;     // 当前输入
    float y;     // 当前输出
    float y_est; // 估计的输出

public:
    // 构造函数：初始化控制器参数
    // 构造函数，初始化控制器
	MFAC(float alpha_init, float beta_init, float *fd_value_);
    float computeControl(float y_current, float ref);
    void reset();
	float Calc(float target_) override;
};

#endif
