#include "MFAC.h"
#include "my_math.h"

MFAC::MFAC(float alpha_init, float beta_init, float *fd_value_) : Controller(fd_value_)
{
	
    alpha = alpha_init;
    beta = beta_init;

    // 初始化输入输出历史
    for (int i = 0; i < 2; i++)
    {
        inputHistory[i] = 0.0f;
        outputHistory[i] = 0.0f;
    }

    u = 0.0f;
    y = 0.0f;
    y_est = 0.0f;
}

// 控制器计算函数，输入当前系统输出（y），返回控制输入（u）
float MFAC::computeControl(float y_current, float ref)
{
    // 更新输出
    y = y_current;

    // 估计输出（使用历史输出计算）
    y_est = outputHistory[1] + beta * (outputHistory[1] - outputHistory[0]);

    // 计算控制输入
    float error = ref - y_est;
    u = inputHistory[1] + alpha * error;

    // 更新历史数据
    inputHistory[0] = inputHistory[1];
    inputHistory[1] = u;

    outputHistory[0] = outputHistory[1];
    outputHistory[1] = y;

    return u;
}


// 控制器计算函数，输入当前系统输出（y），返回控制输入（u）
float MFAC::Calc(float target_)
{
   return this->computeControl(*this->fb_value, target_);
}

// 重置控制器的状态
void MFAC::reset()
{
    for (int i = 0; i < 2; i++)
    {
        inputHistory[i] = 0.0f;
        outputHistory[i] = 0.0f;
    }
    u = 0.0f;
    y = 0.0f;
    y_est = 0.0f;
}