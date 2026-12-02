#include "MyProject.h"

LowPassFilter  currentFilterQ,currentFilterD,velocityFilter;

void LPF_init(void)
{
	currentFilterQ.timeConstant=0.05;
	currentFilterQ.prevOutput=0;
	currentFilterQ.prevTimestamp=0;

	currentFilterD.timeConstant=0.05;
	currentFilterD.prevOutput=0;
	currentFilterD.prevTimestamp=0;

	velocityFilter.timeConstant=0.0001;
	velocityFilter.prevOutput=0;
	velocityFilter.prevTimestamp=0;
}

float LPFoperator(LowPassFilter* filter,float x)
{
	unsigned long nowUs;
	float dt, alpha, y;

	nowUs = SysTick->VAL;
	if(nowUs < filter->prevTimestamp)dt = (float)(filter->prevTimestamp - nowUs)/9*1e-6f;
	else
		dt = (float)(0xFFFFFF - nowUs + filter->prevTimestamp)/9*1e-6f;
	filter->prevTimestamp = nowUs;
	if(dt > 0.3)
	{
		filter->prevOutput = x;
		return x;
	}

	alpha = filter->timeConstant/(filter->timeConstant + dt);
	y = alpha*filter->prevOutput + (1.0f - alpha)*x;
	filter->prevOutput = y;

	return y;
}
