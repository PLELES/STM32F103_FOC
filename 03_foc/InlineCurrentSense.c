#include "MyProject.h"

extern volatile uint16_t adcCurrentRawA;
extern volatile uint16_t adcCurrentRawB;

static float _readADCVoltageInline(int16_t channel)
{
	uint16_t raw;
	switch (channel)
	{
		case CURRENT_ADC_CHANNEL_A: raw = adcCurrentRawA; break;
		case CURRENT_ADC_CHANNEL_B: raw = adcCurrentRawB; break;
		default: return -1.0f;
	}
	return (float)raw * CURRENT_ADC_REFERENCE_VOLTAGE / CURRENT_ADC_MAX_VALUE;
}

int16_t pinA,pinB,pinC;
float gainA,gainB,gainC;
float offsetA,offsetB,offsetC;

void Current_calibrateOffsets(void);

void InlineCurrentSense(float shuntResistor, float gain, int phasePinA, int phasePinB, int phasePinC)
{
	float voltsToAmps;

	pinA = phasePinA;
	pinB = phasePinB;
	pinC = phasePinC;

	voltsToAmps = 1.0 /shuntResistor / gain;

	gainA = voltsToAmps;
	gainB =-voltsToAmps;
	gainC = voltsToAmps;

}

void InlineCurrentSense_Init(void)
{

	Current_calibrateOffsets();
}

void Current_calibrateOffsets(void)
{
	int i;

	offsetA=0;
	offsetB=0;
	offsetC=0;

	for(i=0; i<1000; i++)
	{
		offsetA += _readADCVoltageInline(pinA);
		offsetB += _readADCVoltageInline(pinB);
		if(_isset(pinC)) offsetC += _readADCVoltageInline(pinC);
		user_delay(1);
	}

	offsetA = offsetA/1000;
	offsetB = offsetB/1000;
	if(_isset(pinC)) offsetC = offsetC / 1000;

}

PhaseCurrent_s getPhaseCurrents(void)
{
	PhaseCurrent_s current;

	current.a = (_readADCVoltageInline(pinA) - offsetA)*gainA;
	current.b = (_readADCVoltageInline(pinB) - offsetB)*gainB;
	current.c = (!_isset(pinC)) ? 0 : (_readADCVoltageInline(pinC) - offsetC)*gainC;

	return current;
}
