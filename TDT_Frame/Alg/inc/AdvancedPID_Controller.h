#ifndef _ADVANCEDPID_CONTROLLER_H
#define _ADVANCEDPID_CONTROLLER_H

#include "board.h"
#include "PID_Controller.h"

typedef struct
{
    float kp;
    float ki;
    float kd;
    float i_max;
    float result_max;
} BasePidParam;

typedef struct
{
    float integralSepThre;  // 积分分离阈值
    float integralSepAmpKp; // 积分分离误差放大补偿系数
    float VIntegralIndex;   // 变积分系数
} AdvancedIntegralParam;

typedef struct
{
    bool differInAdvance; // 是否开始微分先行
    float DLPFIndex;      // 微分低通滤波系数
} AdvancedDifferParam;

class Advanced_PID : public PID_Ctrl
{
public:
    BasePidParam *basePidParam = NULL;
    uint8_t baseParamNum = 0;
    AdvancedIntegralParam *adIntegralParam = NULL;
    uint8_t adIntegralNum = 0;
    AdvancedDifferParam *adDifferParam = NULL;
    uint8_t adDifferNum = 0;
    float *ff_value;
    uint8_t ff_value_num;
    uint8_t now_ParamIndex[4] = {0, 0, 0, 0};

    float last_d_err;
    float last_fdValue;

public:
    /// @brief 构造函数
    /// @param fdValue 反馈值地址
    Advanced_PID(float *fdValue) : PID_Ctrl(fdValue) {}

    /// @brief 设置基础PID参数数组
    /// @param basePidParam_ 数组指针
    /// @param num 数组长度
    void setBasePidArray(BasePidParam *basePidParam_, uint8_t num)
    {
        this->baseParamNum = num;
        this->basePidParam = basePidParam_;
    }
    /// @brief 设置高级积分参数数组
    /// @param adIntegralParam_ 数组指针
    /// @param num 数组长度
    void setAdIntegralArray(AdvancedIntegralParam *adIntegralParam_, uint8_t num)
    {
        this->adIntegralNum = num;
        this->adIntegralParam = adIntegralParam_;
    }
    /// @brief 设置高级微分参数数组
    /// @param adDifferParam_ 数组指针
    /// @param num 数组长度
    void setAdDifferArray(AdvancedDifferParam *adDifferParam_, uint8_t num)
    {
        this->adDifferNum = num;
        this->adDifferParam = adDifferParam_;
    }
    /// @brief 设置前馈值数组
    /// @param ff_value_ 数组指针
    /// @param num 数组长度
    void setFfValueArray(float *ff_value_, uint8_t num)
    {
        this->ff_value = ff_value_;
        this->ff_value_num = num;
    }
    /// @brief 设置当前参数ID
    /// @param baseId 基础PID参数
    /// @param adIntegraId 进阶积分参数
    /// @param adDifferId 进阶微分参数
    /// @param FfId 前馈参数
    void setParamIndex(uint8_t baseId, uint8_t adIntegraId,
                       uint8_t adDifferId, uint8_t FfId)
    {
        this->now_ParamIndex[0] = (baseId >= this->baseParamNum) ? 0 : baseId;
        this->now_ParamIndex[1] = (adIntegraId >= this->adIntegralNum) ? 0 : adIntegraId;
        this->now_ParamIndex[2] = (adDifferId >= this->adDifferNum) ? 0 : adDifferId;
        this->now_ParamIndex[3] = (FfId >= this->ff_value_num) ? 0 : FfId;
        uint8_t id = this->now_ParamIndex[0];
        this->factor_set(this->basePidParam[id].kp,
                         this->basePidParam[id].ki,
                         this->basePidParam[id].kd,
                         this->basePidParam[id].i_max,
                         this->basePidParam[id].result_max);
    }
    //float kp_calc() override;
    float ki_calc() override;
    float kd_calc() override;
    float Calc(float target_) override;
};

#endif
