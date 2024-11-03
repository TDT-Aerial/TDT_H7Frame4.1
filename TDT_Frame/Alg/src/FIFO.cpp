#include "FIFO.h"



FIFO::FIFO(uint32_t len)
{
	fifoLen = len;
	fifoPtr = new float[len];
}

FIFO::FIFO(uint32_t len, float *_fifoPtr)
{
	fifoLen = len;
	fifoPtr = _fifoPtr;
}


uint32_t FIFO::circle(uint32_t _max, uint32_t _min, uint32_t now_value)
{
	if (((now_value > _min) && (now_value < max)) || (_max < _min))
	{
		return now_value;
	}
	
	uint32_t fieldLen = max - min;
	while (now_value < _min)
	{
		now_value += fieldLen;
	}
	while (now_value > _max)
	{
		now_value -= fieldLen;
	}
	return now_value;
}

float FIFO::read(uint32_t ptr)
{
	return fifoPtr[circle(fifoLen - 1, 0, ptr + fifoHeadPtr)];
}
void FIFO::renew()
{
	float tmp_sum = 0;
	float tmp_max = fifoPtr[fifoHeadPtr];
	float tmp_min = fifoPtr[fifoHeadPtr];
	uint32_t tmp_max_ptr = fifoHeadPtr;
	uint32_t tmp_min_ptr = fifoHeadPtr;
	float tmp_val;
	for (uint32_t i = 0; i < fifoLen; i++)
	{
		tmp_val = read(i);
		tmp_sum += tmp_val;
		if (tmp_val > tmp_max)
		{
			tmp_max = tmp_val;
			tmp_max_ptr = i;
		}
		if (tmp_val < tmp_min)
		{
			tmp_min = tmp_val;
			tmp_min_ptr = i;
		}
		
	}
	max = tmp_max;
	min = tmp_min;
	max_ptr = tmp_max_ptr;
	min_ptr = tmp_min_ptr;
	ave = tmp_sum/fifoLen;
	
	
	
}


float FIFO::push(float val)
{
	float tmp = fifoPtr[circle(fifoLen - 1, 0, -1 + fifoHeadPtr)];
	fifoPtr[circle(fifoLen - 1, 0, -1 + fifoHeadPtr)] = val;
	fifoHeadPtr = circle(fifoLen - 1, 0, -1 + fifoHeadPtr);
	
	renew();
	
	
	
	return tmp;
}