/**
 * @file Fusion_AHRS.cpp
 * @author liuskywalkerjskd
 * @brief 基于加速度计和陀螺仪的AHRS算法实现
 * @note 移除了原版中所有磁力计相关代码，仅保留加速度计和陀螺仪部分
 */

#include <float.h>
#include <math.h>
#include "Fusion_AHRS.h"

//------------------------------------------------------------------------------
// 定义常量

/**
 * @brief 初始化阶段使用的增益值
 */
#define INITIAL_GAIN (10.0f)

/**
 * @brief 初始化阶段持续时间(秒)
 */
#define INITIALISATION_PERIOD (0.01f)

/**
 * @brief 陀螺仪零偏校正截止频率(Hz)
 */
#define CUTOFF_FREQUENCY (0.02f)

/**
 * @brief 零偏校正超时时间(秒)
 */
#define TIMEOUT (5)

/**
 * @brief 零偏校正阈值(°/s)
 */
#define THRESHOLD (3.0f)

//------------------------------------------------------------------------------
// 静态函数声明

/**
 * @brief 计算重力方向的一半值
 */
static inline FusionVector HalfGravity(const FusionAhrs *const ahrs);

/**
 * @brief 计算加速度计反馈
 */
static inline FusionVector Feedback(const FusionVector sensor, const FusionVector reference);

/**
 * @brief 数值钳制函数
 */
static inline int Clamp(const int value, const int min, const int max);

//------------------------------------------------------------------------------
// AHRS算法函数实现

/**
 * @brief 初始化AHRS算法结构体
 * @param ahrs AHRS算法结构体指针
 */
void FusionAhrsInitialise(FusionAhrs *const ahrs) {
    const FusionAhrsSettings settings = {
            .convention = FusionConventionNwu,  // 默认使用NWU坐标系
            .gain = 0.5f,                      // 默认增益
            .gyroscopeRange = 2000.0f,         // 默认陀螺仪量程2000°/s
            .accelerationRejection = 30.0f,    // 默认加速度拒绝阈值30°
            .recoveryTriggerPeriod = 0,        // 默认恢复触发周期
    };
    FusionAhrsSetSettings(ahrs, &settings);
    FusionAhrsReset(ahrs);
}

/**
 * @brief 重置AHRS算法状态
 * @param ahrs AHRS算法结构体指针
 */
void FusionAhrsReset(FusionAhrs *const ahrs) {
    ahrs->quaternion = FUSION_IDENTITY_QUATERNION;  // 重置为单位四元数
    ahrs->accelerometer = FUSION_VECTOR_ZERO;       // 重置加速度计数据
    ahrs->initialising = true;                      // 设置初始化标志
    ahrs->rampedGain = INITIAL_GAIN;                // 设置初始增益
    ahrs->angularRateRecovery = false;              // 重置角速率恢复标志
    ahrs->halfAccelerometerFeedback = FUSION_VECTOR_ZERO; // 重置加速度反馈
    ahrs->accelerometerIgnored = false;             // 重置加速度忽略标志
    ahrs->accelerationRecoveryTrigger = 0;          // 重置加速度恢复触发器
    ahrs->accelerationRecoveryTimeout = ahrs->settings.recoveryTriggerPeriod; // 重置超时
}

/**
 * @brief 设置AHRS算法参数
 * @param ahrs AHRS算法结构体指针
 * @param settings 参数设置结构体指针
 */
void FusionAhrsSetSettings(FusionAhrs *const ahrs, const FusionAhrsSettings *const settings) {
    ahrs->settings.convention = settings->convention;
    ahrs->settings.gain = settings->gain;
    // 计算陀螺仪有效量程(留2%余量)
    ahrs->settings.gyroscopeRange = settings->gyroscopeRange == 0.0f ? FLT_MAX : 0.98f * settings->gyroscopeRange;
    // 计算加速度拒绝阈值(转换为弧度并计算半角正弦的平方)
    ahrs->settings.accelerationRejection = settings->accelerationRejection == 0.0f ? FLT_MAX : powf(0.5f * sinf(FusionDegreesToRadians(settings->accelerationRejection)), 2);
    ahrs->settings.recoveryTriggerPeriod = settings->recoveryTriggerPeriod;
    ahrs->accelerationRecoveryTimeout = ahrs->settings.recoveryTriggerPeriod;
    
    // 如果增益为0或恢复周期为0，则禁用加速度拒绝
    if ((settings->gain == 0.0f) || (settings->recoveryTriggerPeriod == 0)) {
        ahrs->settings.accelerationRejection = FLT_MAX;
    }
    
    // 如果不是初始化阶段，则直接使用设置增益
    if (ahrs->initialising == false) {
        ahrs->rampedGain = ahrs->settings.gain;
    }
    // 计算增益渐变步长
    ahrs->rampedGainStep = (INITIAL_GAIN - ahrs->settings.gain) / INITIALISATION_PERIOD;
}

/**
 * @brief 更新AHRS算法状态(不使用磁力计)
 * @param ahrs AHRS算法结构体指针
 * @param gyroscope 陀螺仪数据(°/s)
 * @param accelerometer 加速度计数据(g)
 * @param deltaTime 时间步长(秒)
 */
void FusionAhrsUpdateNoMagnetometer(FusionAhrs *const ahrs, const FusionVector gyroscope, const FusionVector accelerometer, const float deltaTime) {
    // 调用主更新函数
    FusionAhrsUpdate(ahrs, gyroscope, accelerometer, deltaTime);
    // 如果在初始化阶段，将航向角设为0
    if (ahrs->initialising) {
        FusionAhrsSetHeading(ahrs, 0.0f);
    }
}

/**
 * @brief 更新AHRS算法状态
 * @param ahrs AHRS算法结构体指针
 * @param gyroscope 陀螺仪数据(°/s)
 * @param accelerometer 加速度计数据(g)
 * @param deltaTime 时间步长(秒)
 */
void FusionAhrsUpdate(FusionAhrs *const ahrs, const FusionVector gyroscope, const FusionVector accelerometer, const float deltaTime) {
#define Q ahrs->quaternion.element

    // 存储加速度计数据
    ahrs->accelerometer = accelerometer;

    // 如果陀螺仪数据超出量程，则重新初始化
    if ((fabsf(gyroscope.axis.x) > ahrs->settings.gyroscopeRange) || 
        (fabsf(gyroscope.axis.y) > ahrs->settings.gyroscopeRange) || 
        (fabsf(gyroscope.axis.z) > ahrs->settings.gyroscopeRange)) {
        const FusionQuaternion quaternion = ahrs->quaternion;
        FusionAhrsReset(ahrs);
        ahrs->quaternion = quaternion;  // 保持当前姿态
        ahrs->angularRateRecovery = true; // 设置角速率恢复标志
    }

    // 在初始化阶段逐渐减小增益
    if (ahrs->initialising) {
        ahrs->rampedGain -= ahrs->rampedGainStep * deltaTime;
        if ((ahrs->rampedGain < ahrs->settings.gain) || (ahrs->settings.gain == 0.0f)) {
            ahrs->rampedGain = ahrs->settings.gain;
            ahrs->initialising = false;         // 结束初始化
            ahrs->angularRateRecovery = false;  // 清除恢复标志
        }
    }

    // 计算算法指示的重力方向(半值)
    const FusionVector halfGravity = HalfGravity(ahrs);

    // 计算加速度计反馈
    FusionVector halfAccelerometerFeedback = FUSION_VECTOR_ZERO;
    ahrs->accelerometerIgnored = true;
    if (FusionVectorIsZero(accelerometer) == false) {
        // 计算归一化加速度计数据与重力方向的反馈
        ahrs->halfAccelerometerFeedback = Feedback(FusionVectorNormalise(accelerometer), halfGravity);
        
        // 检查是否需要忽略加速度计数据
        if (ahrs->initialising || ((FusionVectorMagnitudeSquared(ahrs->halfAccelerometerFeedback) <= ahrs->settings.accelerationRejection))) {
            ahrs->accelerometerIgnored = false;
            ahrs->accelerationRecoveryTrigger -= 9; // 加速恢复
        } else {
            ahrs->accelerationRecoveryTrigger += 1; // 增加触发计数
        }
        
        // 检查是否触发恢复
        if (ahrs->accelerationRecoveryTrigger > ahrs->accelerationRecoveryTimeout) {
            ahrs->accelerationRecoveryTimeout = 0;
            ahrs->accelerometerIgnored = false; // 强制使用加速度计
        } else {
            ahrs->accelerationRecoveryTimeout = ahrs->settings.recoveryTriggerPeriod;
        }
        
        // 钳制触发计数
        ahrs->accelerationRecoveryTrigger = Clamp(ahrs->accelerationRecoveryTrigger, 0, ahrs->settings.recoveryTriggerPeriod);
        
        // 如果不忽略加速度计，则使用反馈
        if (ahrs->accelerometerIgnored == false) {
            halfAccelerometerFeedback = ahrs->halfAccelerometerFeedback;
        }
    }

    // 将陀螺仪数据转换为弧度/秒并缩放0.5倍
    const FusionVector halfGyroscope = FusionVectorMultiplyScalar(gyroscope, FusionDegreesToRadians(0.5f));

    // 将反馈应用到陀螺仪数据
    const FusionVector adjustedHalfGyroscope = FusionVectorAdd(halfGyroscope, FusionVectorMultiplyScalar(halfAccelerometerFeedback, ahrs->rampedGain));

    // 积分四元数变化率
    ahrs->quaternion = FusionQuaternionAdd(ahrs->quaternion, 
        FusionQuaternionMultiplyVector(ahrs->quaternion, 
            FusionVectorMultiplyScalar(adjustedHalfGyroscope, deltaTime)));

    // 归一化四元数
    ahrs->quaternion = FusionQuaternionNormalise(ahrs->quaternion);
#undef Q
}

/**
 * @brief 计算重力方向的一半值
 */
static inline FusionVector HalfGravity(const FusionAhrs *const ahrs) {
#define Q ahrs->quaternion.element
    switch (ahrs->settings.convention) {
        case FusionConventionNwu:
        case FusionConventionEnu: {
            const FusionVector halfGravity = {.axis = {
                    .x = Q.x * Q.z - Q.w * Q.y,
                    .y = Q.y * Q.z + Q.w * Q.x,
                    .z = Q.w * Q.w - 0.5f + Q.z * Q.z,
            }};
            return halfGravity;
        }
        case FusionConventionNed: {
            const FusionVector halfGravity = {.axis = {
                    .x = Q.w * Q.y - Q.x * Q.z,
                    .y = -1.0f * (Q.y * Q.z + Q.w * Q.x),
                    .z = 0.5f - Q.w * Q.w - Q.z * Q.z,
            }};
            return halfGravity;
        }
    }
    return FUSION_VECTOR_ZERO;
#undef Q
}

/**
 * @brief 计算传感器反馈
 */
static inline FusionVector Feedback(const FusionVector sensor, const FusionVector reference) {
    // 如果传感器与参考方向相反，则先归一化叉积结果
    if (FusionVectorDotProduct(sensor, reference) < 0.0f) {
        return FusionVectorNormalise(FusionVectorCrossProduct(sensor, reference));
    }
    return FusionVectorCrossProduct(sensor, reference);
}

/**
 * @brief 数值钳制函数
 */
static inline int Clamp(const int value, const int min, const int max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

/**
 * @brief 获取当前姿态四元数
 */
FusionQuaternion FusionAhrsGetQuaternion(const FusionAhrs *const ahrs) {
    return ahrs->quaternion;
}

/**
 * @brief 设置当前姿态四元数
 */
void FusionAhrsSetQuaternion(FusionAhrs *const ahrs, const FusionQuaternion quaternion) {
    ahrs->quaternion = quaternion;
}

/**
 * @brief 获取重力向量
 */
FusionVector FusionAhrsGetGravity(const FusionAhrs *const ahrs) {
#define Q ahrs->quaternion.element
    const FusionVector gravity = {.axis = {
            .x = 2.0f * (Q.x * Q.z - Q.w * Q.y),
            .y = 2.0f * (Q.y * Q.z + Q.w * Q.x),
            .z = 2.0f * (Q.w * Q.w - 0.5f + Q.z * Q.z),
    }};
    return gravity;
#undef Q
}

/**
 * @brief 获取线性加速度(去除重力影响)
 */
FusionVector FusionAhrsGetLinearAcceleration(const FusionAhrs *const ahrs) {
    switch (ahrs->settings.convention) {
        case FusionConventionNwu:
        case FusionConventionEnu: {
            return FusionVectorSubtract(ahrs->accelerometer, FusionAhrsGetGravity(ahrs));
        }
        case FusionConventionNed: {
            return FusionVectorAdd(ahrs->accelerometer, FusionAhrsGetGravity(ahrs));
        }
    }
    return FUSION_VECTOR_ZERO;
}

/**
 * @brief 获取地球坐标系下的加速度
 */
FusionVector FusionAhrsGetEarthAcceleration(const FusionAhrs *const ahrs) {
#define Q ahrs->quaternion.element
#define A ahrs->accelerometer.axis
    const float qwqw = Q.w * Q.w;
    const float qwqx = Q.w * Q.x;
    const float qwqy = Q.w * Q.y;
    const float qwqz = Q.w * Q.z;
    const float qxqy = Q.x * Q.y;
    const float qxqz = Q.x * Q.z;
    const float qyqz = Q.y * Q.z;
    FusionVector accelerometer = {.axis = {
            .x = 2.0f * ((qwqw - 0.5f + Q.x * Q.x) * A.x + (qxqy - qwqz) * A.y + (qxqz + qwqy) * A.z),
            .y = 2.0f * ((qxqy + qwqz) * A.x + (qwqw - 0.5f + Q.y * Q.y) * A.y + (qyqz - qwqx) * A.z),
            .z = 2.0f * ((qxqz - qwqy) * A.x + (qyqz + qwqx) * A.y + (qwqw - 0.5f + Q.z * Q.z) * A.z),
    }};
    switch (ahrs->settings.convention) {
        case FusionConventionNwu:
        case FusionConventionEnu:
            accelerometer.axis.z -= 1.0f;  // 减去重力影响
            break;
        case FusionConventionNed:
            accelerometer.axis.z += 1.0f;  // 加上重力影响
            break;
    }
    return accelerometer;
#undef Q
#undef A
}

/**
 * @brief 获取AHRS内部状态
 */
FusionAhrsInternalStates FusionAhrsGetInternalStates(const FusionAhrs *const ahrs) {
    const FusionAhrsInternalStates internalStates = {
            .accelerationError = FusionRadiansToDegrees(FusionAsin(2.0f * FusionVectorMagnitude(ahrs->halfAccelerometerFeedback))),
            .accelerometerIgnored = ahrs->accelerometerIgnored,
            .accelerationRecoveryTrigger = ahrs->settings.recoveryTriggerPeriod == 0 ? 0.0f : 
                (float) ahrs->accelerationRecoveryTrigger / (float) ahrs->settings.recoveryTriggerPeriod,
    };
    return internalStates;
}

/**
 * @brief 获取AHRS状态标志
 */
FusionAhrsFlags FusionAhrsGetFlags(const FusionAhrs *const ahrs) {
    const FusionAhrsFlags flags = {
            .initialising = ahrs->initialising,
            .angularRateRecovery = ahrs->angularRateRecovery,
            .accelerationRecovery = ahrs->accelerationRecoveryTrigger > ahrs->accelerationRecoveryTimeout,
    };
    return flags;
}

/**
 * @brief 设置航向角
 */
void FusionAhrsSetHeading(FusionAhrs *const ahrs, const float heading) {
#define Q ahrs->quaternion.element
    // 计算当前偏航角
    const float yaw = atan2f(Q.w * Q.z + Q.x * Q.y, 0.5f - Q.y * Q.y - Q.z * Q.z);
    // 计算当前航向与目标航向差值的一半
    const float halfYawMinusHeading = 0.5f * (yaw - FusionDegreesToRadians(heading));
    // 创建绕Z轴旋转的四元数
    const FusionQuaternion rotation = {.element = {
            .w = cosf(halfYawMinusHeading),
            .x = 0.0f,
            .y = 0.0f,
            .z = -1.0f * sinf(halfYawMinusHeading),
    }};
    // 应用旋转
    ahrs->quaternion = FusionQuaternionMultiply(rotation, ahrs->quaternion);
#undef Q
}

//------------------------------------------------------------------------------
// 陀螺仪零偏校正函数

/**
 * @brief 初始化陀螺仪零偏校正
 * @param offset 校正结构体指针
 * @param sampleRate 采样率(Hz)
 */
void FusionOffsetInitialise(FusionOffset *const offset, const unsigned int sampleRate) {
    // 计算滤波器系数
    offset->filterCoefficient = 2.0f * (float) M_PI * CUTOFF_FREQUENCY * (1.0f / (float) sampleRate);
    offset->timeout = TIMEOUT * sampleRate;  // 计算超时计数
    offset->timer = 0;                       // 重置计时器
    offset->gyroscopeOffset = FUSION_VECTOR_ZERO; // 重置零偏估计
}

/**
 * @brief 更新陀螺仪零偏校正
 * @param offset 校正结构体指针
 * @param gyroscope 原始陀螺仪数据
 * @return 校正后的陀螺仪数据
 */
FusionVector FusionOffsetUpdate(FusionOffset *const offset, FusionVector gyroscope) {
    // 先减去当前零偏估计
    gyroscope = FusionVectorSubtract(gyroscope, offset->gyroscopeOffset);
    
    // 如果陀螺仪数据超过阈值，重置计时器
    if ((fabsf(gyroscope.axis.x) > THRESHOLD) || 
       (fabsf(gyroscope.axis.y) > THRESHOLD) || 
       (fabsf(gyroscope.axis.z) > THRESHOLD)) {
        offset->timer = 0;
        return gyroscope;
    }
    
    // 如果计时器未超时，直接返回
    if (offset->timer < offset->timeout) {
        offset->timer++;
        return gyroscope;
    }
    
    // 更新零偏估计(低通滤波)
    offset->gyroscopeOffset = FusionVectorAdd(offset->gyroscopeOffset, 
        FusionVectorMultiplyScalar(gyroscope, offset->filterCoefficient));
    
    return gyroscope;
}