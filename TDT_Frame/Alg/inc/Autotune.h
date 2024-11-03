#ifndef _AUTOTUNE_H
#define _AUTOTUNE_H


#include "board.h"
#include "pid.h"

#define FILED_VALUE 6	//论域{-6, -5, ... , 5, 6}
#define NB -5
#define NM -3
#define NS -1
#define ZO 0
#define PS 1
#define PM 3
#define PB 5



class Autotune : public Pid
{
private:
	float AutotuneDeltaError;
	float AutotuneThisError;
	float AutotuneLastError;
	//观测值的最大值和最小值
	float Vmax;
	float Vmin;
	//线性化之后的值，也就是偏差和其增量的量化值
	float qValue[2];
	int indexE[2]={0,0};          // 偏差隶属度索引
	float msE[2] = {0, 0};		  // 偏差隶属度
	int indexEC[2] = {0, 0};	  // 偏差增量隶属度索引
	float msEC[2] = {0, 0};		  // 偏差增量隶属度
	float qValueK[3];
	

	void LinearQuantization();
	float membershipFun(float *ms,float qv,int * index);
	void CalcFuzzy();
public:
	float kp_min;
	float kp_max;
	float ki_min;
	float ki_max;
	float kd_min;
	float kd_max;

	Autotune(float _Vmax, float _Vmin) : Pid(), Vmax(_Vmax), Vmin(_Vmin){};
	void AutotuneUpdate();
	void AutotuneCalc(float dest);

};


#endif
//end