#include "MyProject.h"

float getDCCurrent(float motorElectricalAngle)
{
	PhaseCurrent_s current;
	float sign=1;
	float currentAlpha, currentBeta;

	current = getPhaseCurrents();

	if(!current.c)
	{

		currentAlpha = current.a;
		currentBeta = _1_SQRT3 * current.a + _2_SQRT3 * current.b;
	}
	else
	{

		float mid = (1.f/3) * (current.a + current.b + current.c);
		float a = current.a - mid;
		float b = current.b - mid;
		currentAlpha = a;
		currentBeta = _1_SQRT3 * a + _2_SQRT3 * b;
	}

	if(motorElectricalAngle)sign = (currentBeta * _cos(motorElectricalAngle) - currentAlpha*_sin(motorElectricalAngle)) > 0 ? 1 : -1;

	return sign*_sqrt(currentAlpha*currentAlpha + currentBeta*currentBeta);
}

DQCurrent_s getFOCCurrents(float angleEl)
{
	PhaseCurrent_s current;
	float currentAlpha, currentBeta;
	float cosAngle,sinAngle;
	DQCurrent_s result;

	current = getPhaseCurrents();

	if(!current.c)
	{

		currentAlpha = current.a;
		currentBeta = _1_SQRT3 * current.a + _2_SQRT3 * current.b;
	}
	else
	{

		float mid = (1.f/3) * (current.a + current.b + current.c);
		float a = current.a - mid;
		float b = current.b - mid;
		currentAlpha = a;
		currentBeta = _1_SQRT3 * a + _2_SQRT3 * b;
	}

	cosAngle = _cos(angleEl);
	sinAngle = _sin(angleEl);
	result.d = currentAlpha * cosAngle + currentBeta * sinAngle;
	result.q = currentBeta * cosAngle - currentAlpha * sinAngle;
	return result;
}
