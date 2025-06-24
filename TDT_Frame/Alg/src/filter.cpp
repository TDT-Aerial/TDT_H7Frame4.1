/******************************
File name: TDT_Alg\src\filter.cpp
Description: 滤波器算法，集成卡尔曼，低通
function:
	——————————————————————————————————————————————————————————————————————————
	void Lpf2p::SetCutoffFreq(float sample_freq, float cutoff_freq)
	——————————————————————————————————————————————————————————————————————————
	float Lpf2p::Apply(float sample)
	——————————————————————————————————————————————————————————————————————————
	double Kf::KalmanFilter(const double ResrcData,double ProcessNoise_Q,double MeasureNoise_R,uint8_t kind)
	——————————————————————————————————————————————————————————————————————————
Author: 祖传
Version: 1.1.1.191112_alpha
Date: 19.11.12
History: 
	——————————————————————————————————————————————————————————————————————————
	19.11.19 肖银河-将滤波函数改写为类
	——————————————————————————————————————————————————————————————————————————
	19.11.12 首次完成
	——————————————————————————————————————————————————————————————————————————
	24.1.12 liuskywalkerjskd-添加滤波算法
	——————————————————————————————————————————————————————————————————————————
****************************  */
#include "filter.h"
#include "math.h"


#define M_PI_F 3.1415926f

#define KALMAN_Q		0.03
#define KALMAN_R        10.0000


/**
  * @brief 设置低通滤波截止频率
  */
void Lpf2p::SetCutoffFreq(float sample_freq, float cutoff_freq)
{
	float fr =0;  
	float ohm =0;
	float c =0;

	fr= sample_freq/cutoff_freq;
	ohm=tanf(M_PI_F/fr);
	c=1.0f+2.0f*cosf(M_PI_F/4.0f)*ohm + ohm*ohm;

	_cutoff_freq1 = cutoff_freq;
	
	if (_cutoff_freq1 > 0.0f) 
	{
		_b01 = ohm*ohm/c;
		_b11 = 2.0f*_b01;
		_b21 = _b01;
		_a11 = 2.0f*(ohm*ohm-1.0f)/c;
		_a21 = (1.0f-2.0f*cosf(M_PI_F/4.0f)*ohm+ohm*ohm)/c;
	}
}

/**
  * @brief 获取输出
  */
float Lpf2p::Apply(float sample)
{
	float delay_element_0 = 0, output=0;
	if (_cutoff_freq1 <= 0.0f) 
	{
		// no filtering
		return sample;
	}
	else
	{
		delay_element_0 = sample - _delay_element_11 * _a11 - _delay_element_21 * _a21;
		// do the filtering
		if (isnan(delay_element_0) || isinf(delay_element_0)) {
				// don't allow bad values to propogate via the filter
				delay_element_0 = sample;
		}
		output = delay_element_0 * _b01 + _delay_element_11 * _b11 + _delay_element_21 * _b21;

		_delay_element_21 = _delay_element_11;
		_delay_element_11 = delay_element_0;

		// return the value.  Should be no need to check limits
		return output;
	}
}
/**
  * @brief IIR高通滤波器设置截止频率和采样频率
  */
void Hpf2p::SetCutoffFreq(float sample_freq, float cutoff_freq)
{
	float omega = 2.0f*M_PI_F*cutoff_freq/sample_freq ;
	float sine = sinf(omega) ;
	float cosine = cosf(omega) ;
	float alp = sine / 2.0f ;
	
	_cutoff_freq1 = cutoff_freq;
	
	if (_cutoff_freq1 > 0.0f) 
	{
		_b0 = (1.0f+cosine)/2.0f;
		_b1 = -(1.0f+cosine);
		_b2 = (1.0f+cosine)/2.0f;
		_a0 = 1.0f+alp;
		_a1 = -2.0f*cosine;
		_a2 = 1.0f-alp;
	}
}
/**
  * @brief 获取输出
  */
float Hpf2p::Apply(float sample)
{
	float delay_element_0 = 0, output=0;
	if (_cutoff_freq1 <= 0.0f) 
	{
		// no filtering
		return sample;
	}
	else
	{
		delay_element_0 = sample ;
		// do the filtering
		if (isnan(delay_element_0) || isinf(delay_element_0)) {
				// don't allow bad values to propogate via the filter
				delay_element_0 = sample;
		}
		output = (delay_element_0 * _b0 + _delay_element_11 * _b1 + _delay_element_21 * _b2 - _a1 * _delay_out_11 - _a2 * _delay_out_21)/_a0;
	
		_delay_out_21 = _delay_out_11 ;
		_delay_out_11 = output ;
		_delay_element_21 = _delay_element_11;
		_delay_element_11 = delay_element_0;
		
		// return the value.  Should be no need to check limits
		return output;
	}
}
/**
  * @brief IIR带通滤波器中心频率和采样频率设置
  */
void Bpf2p::SetCutoffFreq(float sample_freq, float cutoff_freq)
{
	float Q=1.0f ;
	float omega = 2.0f*M_PI_F*cutoff_freq/sample_freq ;
	float sine = sinf(omega) ;
	float cosine = cosf(omega) ;
	float alp = sine / 2.0f / Q ;
	
	_cutoff_freq1 = cutoff_freq;
	
	if (_cutoff_freq1 > 0.0f) 
	{
		_b0 = (sine)/2.0f;
		_b1 = 0.0f;
		_b2 = -(sine)/2.0f;
		_a0 = 1.0f+alp;
		_a1 = -2.0f*cosine;
		_a2 = 1.0f-alp;
	}
}
/**
  * @brief IIR带通滤波器获取输出
  */
float Bpf2p::Apply(float sample)
{
	float delay_element_0 = 0, output=0;
	if (_cutoff_freq1 <= 0.0f) 
	{
		// no filtering
		return sample;
	}
	else
	{
		delay_element_0 = sample ;
		// do the filtering
		if (isnan(delay_element_0) || isinf(delay_element_0)) {
				// don't allow bad values to propogate via the filter
				delay_element_0 = sample;
		}
		output = (delay_element_0 * _b0 + _delay_element_11 * _b1 + _delay_element_21 * _b2 - _a1 * _delay_out_11 - _a2 * _delay_out_21)/_a0;
	
		_delay_out_21 = _delay_out_11 ;
		_delay_out_11 = output ;
		_delay_element_21 = _delay_element_11;
		_delay_element_11 = delay_element_0;
		
		// return the value.  Should be no need to check limits
		return output;
	}
}

/**
  * @brief 卡尔曼滤波函数
  * @note 	Q：过程噪声，Q增大，动态响应变快，收敛稳定性变坏
	R：测量噪声，R增大，动态响应变慢，收敛稳定性变好
  */
double Kf::KalmanFilter(const double ResrcData,double ProcessNoise_Q,double MeasureNoise_R)
{
   double R = MeasureNoise_R;
   double Q = ProcessNoise_Q;
   double x_mid;
   double x_now;
   double p_mid ;
   double p_now;
   double kg;
   x_mid=x_last;
   p_mid=p_last+Q;
   kg=p_mid/(p_mid+R);
   x_now=x_mid+kg*(ResrcData-x_mid);

   p_now=(1-kg)*p_mid;
   p_last = p_now;
   x_last = x_now;
   return x_now;
}


// 构造函数定义
MotorKalmanFilter::MotorKalmanFilter(double initial_angle, double initial_speed,
                                     double angle_noise_var, double speed_noise_var,
                                     double obs_angle_noise_var, double obs_speed_noise_var)
{
    // 初始化状态估计
    x_hat[0] = initial_angle;
    x_hat[1] = initial_speed;

    // 状态协方差矩阵初始化
    P[0][0] = 1.0;  P[0][1] = 0.0;
    P[1][0] = 0.0;  P[1][1] = 1.0;

    // 过程噪声协方差矩阵
    generateQMatrix(angle_noise_var, speed_noise_var);

    // 观测噪声协方差矩阵
    generateRMatrix(obs_angle_noise_var, obs_speed_noise_var);
}

// 生成过程噪声矩阵 Q
void MotorKalmanFilter::generateQMatrix(double angle_noise_var, double speed_noise_var)
{
    Q[0][0] = angle_noise_var; Q[0][1] = 0.0;
    Q[1][0] = 0.0; Q[1][1] = speed_noise_var;
}

// 生成观测噪声矩阵 R
void MotorKalmanFilter::generateRMatrix(double obs_angle_noise_var, double obs_speed_noise_var)
{
    R[0][0] = obs_angle_noise_var; R[0][1] = 0.0;
    R[1][0] = 0.0; R[1][1] = obs_speed_noise_var;
}

// 将编码器值转换为角度（每圈8191个编码器值）
double MotorKalmanFilter::encoderValueToAngle(int16_t encoder_value) const
{
    const double ENCODER_RESOLUTION = 8191.0;
    const double TWO_PI = 2.0 * 3.141592653589793;
    return (static_cast<double>(encoder_value) / ENCODER_RESOLUTION) * TWO_PI;
}

// 将速度从rpm转换为弧度每秒
double MotorKalmanFilter::speedToRadPerSec(int16_t speed) const
{
    const double TWO_PI = 2.0 * 3.141592653589793;
    return (static_cast<double>(speed) * TWO_PI / 60.0);
}

// 卡尔曼滤波步骤
void MotorKalmanFilter::filterStep(int16_t encoder_value, int16_t speed)
{
   // 将编码器值转换为角度和速度
	// 将编码器值转换为角度和速度
	double angle = encoderValueToAngle(encoder_value);
	double angular_speed = speedToRadPerSec(speed);

	float dt = sysTimer_getTimeS() - last_tim;
	last_tim = sysTimer_getTimeS();
	if (dt < 0.0005)
	{
		dt = 0.001;
	}
	
	// 预测步骤
	x_hat_minus[0] = x_hat[0] + x_hat[1] * dt;  // 角度预测，dt = 0.01秒
	x_hat_minus[1] = x_hat[1];  // 速度预测

	// 更新协方差矩阵预测
	P_minus[0][0] = P[0][0] + P[0][1] * 0.01 + P[1][0] * 0.01;
	P_minus[0][1] = P[0][1];
	P_minus[1][0] = P[1][0];
	P_minus[1][1] = P[1][1] + Q[1][1] * 0.01;

	// 计算S（加权协方差）
	double S = H_matrix[0][0] * P_minus[0][0] + H_matrix[0][1] * P_minus[1][0] + R[0][0];

	// 计算卡尔曼增益K
	K[0][0] = P_minus[0][0] * H_matrix[0][0] / S;
	K[1][0] = P_minus[1][1] * H_matrix[0][0] / S;  // 只需要 K[1][0]，而不是 K[1][1]

	// 观测值
	z[0] = angle;           // 角度观测值
	z[1] = angular_speed;   // 角速度观测值

	// 更新状态估计
	x_hat[0] = x_hat_minus[0] + K[0][0] * (z[0] - (H_matrix[0][0] * x_hat_minus[0] + H_matrix[0][1] * x_hat_minus[1]));
	x_hat[1] = x_hat_minus[1] + K[1][0] * (z[1] - (H_matrix[1][0] * x_hat_minus[0] + H_matrix[1][1] * x_hat_minus[1]));

	// 更新协方差矩阵
	double I_KH[2][2] = {{1 - K[0][0] * H_matrix[0][0], -K[0][0] * H_matrix[0][1]},
						 {-K[1][0] * H_matrix[1][0], 1 - K[1][0] * H_matrix[1][1]}};

	P[0][0] = I_KH[0][0] * P_minus[0][0] + I_KH[0][1] * P_minus[1][0];
	P[0][1] = I_KH[0][0] * P_minus[0][1] + I_KH[0][1] * P_minus[1][1];
	P[1][0] = I_KH[1][0] * P_minus[0][0] + I_KH[1][1] * P_minus[1][0];
	P[1][1] = I_KH[1][0] * P_minus[0][1] + I_KH[1][1] * P_minus[1][1];


}