/**
 * @brief :牛顿迭代法
 * @date :24.03.14
 * @author :杨沛璠
 * @note History:
 * 		25.05.02 首次完成
*/
#include "NewtonMethod.h"


double NM_Equation::Solve(double dest, double x0)
{
    double x = x0, fp, f;

    uint16_t t = 0;

    while ((t < maxTime) && (abs(f - dest) > maxDifference))
    {
        /* code */
        f = equationFunc(x);
        fp = (equationFunc(x*h/2 + x) - equationFunc(-x*h/2 + x))/(x*h);
        x -= f/fp;
        t++;
    }
    if (t == maxTime)
    {
        Solvable = 0;
    }
    else
    {
        solve = x;
        Solvable = 1;
    }
    if (abs(f - dest) < maxDifference)
    {
        solve = x;
        Solvable = 1;
    }
    return x;


}