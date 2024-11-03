/******************************
File name: TDT_Alg\src\filter.cpp
Description: ÂË²¨Æ÷Ëã·¨£¬¼¯³É¿¨¶ûÂü£¬µÍÍ¨
function:
	¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª
	void Lpf2p::SetCutoffFreq(float sample_freq, float cutoff_freq)
	¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª
	float Lpf2p::Apply(float sample)
	¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª
	double Kf::KalmanFilter(const double ResrcData,double ProcessNoise_Q,double MeasureNoise_R,uint8_t kind)
	¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª
Author: ×æ´«
Version: 1.1.1.191112_alpha
Date: 19.11.12
History: 
	¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª
	19.11.19 Ð¤ÒøºÓ-½«ÂË²¨º¯Êý¸ÄÐ´ÎªÀà
	¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª
	19.11.12 Ê×´ÎÍê³É
	¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª
	24.1.12 liuskywalkerjskd-Ìí¼ÓÂË²¨Ëã·¨
	¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª
****************************  */
#include "filter.h"
#include "math.h"


#define M_PI_F 3.1415926f

#define KALMAN_Q		0.03
#define KALMAN_R        10.0000


/**
  * @brief ÉèÖÃµÍÍ¨ÂË²¨½ØÖ¹ÆµÂÊ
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
  * @brief »ñÈ¡Êä³ö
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
  * @brief IIR¸ßÍ¨ÂË²¨Æ÷ÉèÖÃ½ØÖ¹ÆµÂÊºÍ²ÉÑùÆµÂÊ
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
  * @brief »ñÈ¡Êä³ö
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
  * @brief IIR´øÍ¨ÂË²¨Æ÷ÖÐÐÄÆµÂÊºÍ²ÉÑùÆµÂÊÉèÖÃ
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
  * @brief IIR´øÍ¨ÂË²¨Æ÷»ñÈ¡Êä³ö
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
  * @brief ¿¨¶ûÂüÂË²¨º¯Êý
  * @note 	Q£º¹ý³ÌÔëÉù£¬QÔö´ó£¬¶¯Ì¬ÏìÓ¦±ä¿ì£¬ÊÕÁ²ÎÈ¶¨ÐÔ±ä»µ
	R£º²âÁ¿ÔëÉù£¬RÔö´ó£¬¶¯Ì¬ÏìÓ¦±äÂý£¬ÊÕÁ²ÎÈ¶¨ÐÔ±äºÃ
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





