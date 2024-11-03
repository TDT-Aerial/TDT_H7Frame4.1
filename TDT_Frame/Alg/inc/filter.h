/*****************************************************************************
File name: TDT_Alg\src\filter.cpp
Description: ÂË²¨Æ÷Ëã·¨£¬¼¯³É¿¨¶ûÂü£¬µÍÍ¨
function:
Author: ×æ´«
Version: 1.1.1.191112_alpha
Date: 19.11.12
History: 
	¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª
	19.11.19 Ð¤ÒøºÓ-½«ÂË²¨º¯Êý¸ÄÐ´ÎªÀà
	¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª
	19.11.12 Ê×´ÎÍê³É
	¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª¡ª
*****************************************************************************/
#ifndef _FILTER_H
#define _FILTER_H

#include "board.h"



//µÍÍ¨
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


//¿¨¶ûÂü
class Kf{

private:
	double x_last;
	double p_last;
public:
	double KalmanFilter(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);

};


#endif
