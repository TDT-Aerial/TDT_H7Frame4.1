#ifndef _CONTROLLER_H
#define _CONTROLLER_H

#include "board.h"

class Controller
{
public:
	float* fb_value;
	float target;
	float result;
	
	Controller(){};
	Controller(float* fb_value_) : fb_value(fb_value_){};
	virtual float Calc(float target_){return 0;}
	virtual void reset(){}
	
	
};

#endif
