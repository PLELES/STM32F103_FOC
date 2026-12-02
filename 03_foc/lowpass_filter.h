#ifndef LOWPASS_FILTER_H
#define LOWPASS_FILTER_H

typedef struct
{
	float timeConstant;
	float prevOutput;
	unsigned long prevTimestamp;
} LowPassFilter;

extern LowPassFilter  currentFilterQ,currentFilterD,velocityFilter;

void LPF_init(void);
float LPFoperator(LowPassFilter* filter,float x);

#endif
