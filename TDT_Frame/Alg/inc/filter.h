/*****************************************************************************
File name: TDT_Alg\src\filter.cpp
Description: �˲����㷨�����ɿ���������ͨ
function:
Author: �洫
Version: 1.1.1.191112_alpha
Date: 19.11.12
History: 
	����������������������������������������������������������������������������������������������������������������������������������������������������
	19.11.19 Ф����-���˲�������дΪ��
	����������������������������������������������������������������������������������������������������������������������������������������������������
	19.11.12 �״����
	����������������������������������������������������������������������������������������������������������������������������������������������������
*****************************************************************************/
#ifndef _FILTER_H
#define _FILTER_H

#include "board.h"



//��ͨ
class Lpf2p{
private:
	 float           _cutoff_freq1; 
	 float           _a11;
	 float           _a21;
	 float           _b01;
	 float           _b11;
	 float           _b21;
	 float           _delay_element_11;        // buffered sample -1
	 float           _delay_element_21;        // buffered sample -2
public:
	void SetCutoffFreq(float sample_freq, float cutoff_freq);
	float Apply(float sample);
	
};

class Hpf2p{
	private :
		float           _cutoff_freq1; 
		float           _a0;
		float           _a1;
		float			_a2;
		float           _b0;
		float           _b1;
		float           _b2;
		float           _delay_element_11;        // buffered sample -1
		float           _delay_element_21;        // buffered sample -2
		float 			_delay_out_11 ;
		float 			_delay_out_21 ;
	public:
		void SetCutoffFreq(float sample_freq, float cutoff_freq);
		float Apply(float sample);
};

class Bpf2p{
	private :
		float           _cutoff_freq1; 
		float           _a0;
		float           _a1;
		float			_a2;
		float           _b0;
		float           _b1;
		float           _b2;
		float           _delay_element_11;        // buffered sample -1
		float           _delay_element_21;        // buffered sample -2
		float 			_delay_out_11 ;
		float 			_delay_out_21 ;
	public:
		void SetCutoffFreq(float sample_freq, float cutoff_freq);
		float Apply(float sample);
};


//������
class Kf{

private:
	double x_last;
	double p_last;
public:
	double KalmanFilter(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);

};


// ����ϵͳ������س���
const int ENCODER_RESOLUTION = 8192; // �������ֱ��ʣ�����Ϊ8192��������8192�����������Ƕȣ�ʵ�ʿ�����8191 + 1��
const double TWO_PI = 6.28318530718; // 2 * pi
// �������˲��࣬���ڵ���ǶȺ��ٶ��ںϣ�������ΪMotor_Kf
class MotorKalmanFilter {
public:
    // ���캯��
    MotorKalmanFilter(double initial_angle, double initial_speed,
                      double angle_noise_var, double speed_noise_var,
                      double obs_angle_noise_var, double obs_speed_noise_var);

    // �������˲�����
    void filterStep(int16_t encoder_value, int16_t speed);

    // ��ȡ��ǰ���ƵĽǶ�
    double getFilteredAngle() const { return x_hat[0]; }

    // ��ȡ��ǰ���Ƶ��ٶ�
    double getFilteredSpeed() const { return x_hat[1]; }

public:
	float last_tim = 0;
    double x_hat[2]; // ״̬���ƣ�[�Ƕȣ����ȣ����ٶȣ�����/�룩]
    double P[2][2]; // ״̬Э�������
    double Q[2][2]; // ��������Э�������
    double R[2][2]; // �۲�����Э�������
    double z[2];    // �۲�ֵ���ǶȺ��ٶ�
    double x_hat_minus[2];
    double P_minus[2][2];
    double K[2][2]; // ����������
    double I[2][2] = { {1.0, 0.0}, {0.0, 1.0} };

    // ״̬ת�ƾ���A������û�м��ٶȣ�
    double A_matrix[2][2] = { {1.0, 0.0}, {0.0, 1.0} };

    // �۲����H
    static constexpr double H_matrix[2][2] = { {1.0, 0.0}, {0.0, 1.0} };

    // ���ݽǶȺ��ٶ��������ɹ�������Э�������
    void generateQMatrix(double angle_noise_var, double speed_noise_var);

    // ���ݹ۲�ǶȺ��ٶ��������ɹ۲�����Э�������
    void generateRMatrix(double obs_angle_noise_var, double obs_speed_noise_var);

    // ��������ֵת��Ϊ�Ƕ�
    double encoderValueToAngle(int16_t encoder_value) const;

    // ���ٶȴ�rpmת��Ϊ����ÿ��
    double speedToRadPerSec(int16_t speed) const;
};


class spdLimitedFilter
{
public:
	float max_spd;
	float max_d_value;
	float value;
	float last_t_s;
	float d_t_s;
	spdLimitedFilter(float max_spd_) : max_spd(max_spd_){}
	float calc(float v)
	{
		if (max_spd < 0)
			return v;
		
		d_t_s = sysTimer_getTimeS() - last_t_s;
		last_t_s = sysTimer_getTimeS();
		max_d_value = fabs(max_spd * d_t_s);
		LIMIT_MIN_MAX(v, value-max_d_value, value+max_d_value);
		value = v;
		return value;
	}
};

class accLimitedFilter
{
public:
	float max_acc;
	float max_spd;
	float value;
	float spd;
	float max_d_spd;
	float max_d_value_p;
	float max_d_value_n;
	Cycle filter_cycle;
	accLimitedFilter(float max_spd_, float max_acc_) : max_acc(max_acc_),max_spd(max_spd_){}
	float calc(float v)
	{
		float d_t_s = (float)filter_cycle.get_Cycle()/1e6f;
		max_d_spd = max_acc*d_t_s;
		max_d_value_p = MIN((spd + max_d_spd), max_spd)*d_t_s;
		max_d_value_n = MAX((spd - max_d_spd), -max_spd)*d_t_s;
		
		
		LIMIT_MIN_MAX(v, value+max_d_value_n, value+max_d_value_p);
		spd = (v - value)/d_t_s;
		value = v;
		return value;
	}
};

template <typename T, int WindowSize>
class MovingAverageFilter {
private:
    T window[WindowSize];
    int index;
    T sum;
    int count;

public:
    MovingAverageFilter() : index(0), sum(0), count(0) {
        for (int i = 0; i < WindowSize; ++i) {
            window[i] = 0;
        }
    }

    T process(T input) {
        if (count < WindowSize) {
            sum += input;
            window[index] = input;
            ++count;
            index = (index + 1) % WindowSize;
            return sum / static_cast<T>(count);
        } else {
            sum -= window[index];
            sum += input;
            window[index] = input;
            index = (index + 1) % WindowSize;
            return sum / static_cast<T>(WindowSize);
        }
    }
};
#endif
