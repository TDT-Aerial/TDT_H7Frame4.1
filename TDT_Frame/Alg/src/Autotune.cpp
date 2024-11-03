/******************************************************************************************************************
 * @file       : Autotune.cpp
 * @brief      : 模糊自适应pid扩展程序（基于大框架的pid）
 * @author      : 杨沛璠
 * @emil:      : 2651779836@qq.com
 * @version    : 1.0.0.0
 * 				在本版本成功优化了共轴麦轮的控制，实现了共轴麦轮的急刹等效果
 * @date       : 2023/12/09
 * @note	   : 参考资料：https://blog.csdn.net/lihaoyubiss/article/details/122688409?ops_request_misc=%257B%2522r
 * @history    :
 * 				2023/12/09 首次完成
 ******************************************************************************************************************/
#include "Autotune.h"
#include "my_math.h"

#define KP_DK 0.1 // pid参数调控精度




// 模糊控制规则表
int8_t ruleKp[7][7] = {
	{PB, PB, PM, PM, PS, ZO, ZO},
	{PB, PB, PM, PS, PS, ZO, NS},
	{PM, PM, PM, PS, ZO, NS, NS},
	{PM, PM, PS, ZO, NS, NM, NM},
	{PS, PS, ZO, NS, NS, NM, NM},
	{PS, ZO, NS, NM, NM, NM, NB},
	{ZO, ZO, NM, NM, NM, NB, NB},
};
int8_t ruleKi[7][7] = {{NB, NB, NM, NM, NS, ZO, ZO},
					   {NB, NB, NM, NS, NS, ZO, ZO},
					   {NB, NM, NS, NS, ZO, PS, PS},
					   {NM, NM, NS, ZO, PS, PM, PM},
					   {NM, NS, ZO, PS, PS, PM, PB},
					   {ZO, ZO, PS, PS, PM, PB, PB},
					   {ZO, ZO, PS, PM, PM, PB, PB}};

int8_t ruleKd[7][7] = {{PS, NS, NB, NB, NB, NM, PS},
					   {PS, NS, NB, NM, NM, NS, ZO},
					   {ZO, NS, NM, NM, NS, NS, ZO},
					   {ZO, NS, NS, NS, NS, NS, ZO},
					   {ZO, ZO, ZO, ZO, ZO, ZO, ZO},
					   {PB, PS, PS, PS, PS, PS, PB},
					   {PB, PM, PM, PM, PS, PS, PB}};
/**
 * @brief		:构造函数
 * @param		:反馈值的最大值
 * @param		:反馈值的最小值
 * @note		:要开始自动调参还需要设置Autotune对象中pid值的取值范围以及给pid值赋合理初值，其余与普通pid对象的使用相同
 * @example		:
 *  Autotune vxOuter(6600,-6600);
    chassisVyOuter.kp = 0.003f;
	chassisVyOuter.ki = 0.08f;
	chassisVyOuter.kd = 0.0003f;
	chassisVyOuter.integralErrorMax = 10;
	chassisVyOuter.resultMax = 20;			
	vxOuter.setPlanNum(1);
	vxOuter.paramPtr = &chassisVyOuter;
	vxOuter.fbValuePtr[0] = &realChaVx;
	vxOuter.kp_max = 0.003f;
	vxOuter.kp_min = 0.002f;
	vxOuter.kd_min = 0;
	vxOuter.kd_max = 0;
	vxOuter.ki_min = 0.0003f;
	vxOuter.ki_max = 0.0005f;	
 */
//Autotune::Autotune(float _Vmax, float _Vmin) : Pid(), Vmax(_Vmax), Vmin(_Vmin)
//{
//}
/**
 * @brief		：线性量化函数，将pid的误差映射到论域中
 */
void Autotune::LinearQuantization()
{
	AutotuneThisError = this->error;
	deltaError = AutotuneThisError - AutotuneLastError;
	AutotuneLastError = AutotuneThisError;

	qValue[0] = FILED_VALUE * AutotuneThisError / (Vmax - Vmin);
	qValue[1] = (FILED_VALUE / 2) * AutotuneDeltaError / (Vmax - Vmin);
}

/**
 * @brief		:隶属度函数
 * @param		:ms 隶属度数组指针
 * @param		:qv 模糊量化后的参数
 * @param		:index 偏差增量隶属度索引数组指针
 */

float Autotune::membershipFun(float *ms, float qv, int *index)
{
	if ((qv >= NB) && (qv < NM))
	{
		index[0] = 0;
		index[1] = 1;
		ms[0] = -0.5 * qv - 2.0; // y=-0.5x-2.0
		ms[1] = 0.5 * qv + 3.0;	 // y=0.5x+3.0
	}
	else if ((qv >= NM) && (qv < NS))
	{
		index[0] = 1;
		index[1] = 2;
		ms[0] = -0.5 * qv - 1.0; // y=-0.5x-1.0
		ms[1] = 0.5 * qv + 2.0;	 // y=0.5x+2.0
	}
	else if ((qv >= NS) && (qv < ZO))
	{
		index[0] = 2;
		index[1] = 3;
		ms[0] = -0.5 * qv;		// y=-0.5x
		ms[1] = 0.5 * qv + 1.0; // y=0.5x+1.0
	}
	else if ((qv >= ZO) && (qv < PS))
	{
		index[0] = 3;
		index[1] = 4;
		ms[0] = -0.5 * qv + 1.0; // y=-0.5x+1.0
		ms[1] = 0.5 * qv;		 // y=0.5x
	}
	else if ((qv >= PS) && (qv < PM))
	{
		index[0] = 4;
		index[1] = 5;
		ms[0] = -0.5 * qv + 2.0; // y=-0.5x+2.0
		ms[1] = 0.5 * qv - 1.0;	 // y=0.5x-1.0
	}
	else if ((qv >= PM) && (qv <= PB))
	{
		index[0] = 5;
		index[1] = 6;
		ms[0] = -0.5 * qv + 3.0; // y=-0.5x+3.0
		ms[1] = 0.5 * qv - 2.0;	 // y=0.5x-2.0
	}

	return 0;
}

/**
 * @brief		:去模糊化函数
 */
void Autotune::CalcFuzzy()
{
	LinearQuantization();
	membershipFun(msE, qValue[0], indexE);
	membershipFun(msEC, qValue[1], indexEC);
	qValueK[0] = msE[0] * (msEC[0] * ruleKp[indexE[0]][indexEC[0]] + msEC[1] * ruleKp[indexE[0]][indexEC[1]]) + msE[1] * (msEC[0] * ruleKp[indexE[1]][indexEC[0]] + msEC[1] * ruleKp[indexE[1]][indexEC[1]]);
	qValueK[1] = msE[0] * (msEC[0] * ruleKi[indexE[0]][indexEC[0]] + msEC[1] * ruleKi[indexE[0]][indexEC[1]]) + msE[1] * (msEC[0] * ruleKi[indexE[1]][indexEC[0]] + msEC[1] * ruleKi[indexE[1]][indexEC[1]]);
	qValueK[2] = msE[0] * (msEC[0] * ruleKd[indexE[0]][indexEC[0]] + msEC[1] * ruleKd[indexE[0]][indexEC[1]]) + msE[1] * (msEC[0] * ruleKd[indexE[1]][indexEC[0]] + msEC[1] * ruleKd[indexE[1]][indexEC[1]]);
	paramPtr->kp += KP_DK * qValueK[0] * (kp_max - kp_min) / FILED_VALUE;
	paramPtr->ki += KP_DK * qValueK[1] * (ki_max - ki_min) / FILED_VALUE;
	paramPtr->kd += KP_DK * qValueK[2] * (kd_max - kd_min) / FILED_VALUE;

	paramPtr->kp = LIMIT(paramPtr->kp, kp_min, kp_max);
	paramPtr->ki = LIMIT(paramPtr->ki, ki_min, ki_max);
	paramPtr->kd = LIMIT(paramPtr->kd, kd_min, kd_max);
}

/**
 * @brief		:自动调参，如果需要自动调参，则将这个函数加入到每次循环中
 */
void Autotune::AutotuneUpdate()
{
	CalcFuzzy();
}




void Autotune::AutotuneCalc(float dest)
{
	CalcFuzzy();
	Calculate(dest);
}