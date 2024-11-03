#ifndef _FIFO_H
#define _FIFO_H

#include "board.h"

class FIFO
{
private:
	uint32_t  fifoLen;
	float* fifoPtr;
	uint32_t fifoHeadPtr;
	
	
	

	

	uint32_t circle(uint32_t _max, uint32_t _min, uint32_t now_value);
	void renew();
		
public:
	
	float max;
	uint32_t max_ptr;
	float min;
	uint32_t min_ptr;
	float ave;
	
	


	FIFO(uint32_t len);
	FIFO(uint32_t len, float* _fifoPtr);

	float push(float val);
	//float getBack();
	float read(uint32_t ptr);

	
};



#endif
