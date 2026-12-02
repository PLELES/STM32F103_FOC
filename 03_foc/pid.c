#include "MyProject.h"

PIDController  currentPidQ,currentPidD,velocityPid,anglePid;

void PID_init(void)
{
	velocityPid.kp=0.05f;
	velocityPid.ki=0;
	velocityPid.kd=0.05f;
	velocityPid.outputRamp=0;

	velocityPid.prevError=0;
	velocityPid.prevOutput=0;
	velocityPid.prevIntegral=0;
	velocityPid.prevTimestamp=0;

	anglePid.kp=10;
	anglePid.ki=0;
	anglePid.kd=10;
	anglePid.outputRamp=0;

	anglePid.prevError=0;
	anglePid.prevOutput=0;
	anglePid.prevIntegral=0;
	anglePid.prevTimestamp=0;

	currentPidQ.kp=15;
	currentPidQ.ki=18;
	currentPidQ.kd=15;
	currentPidQ.outputRamp=0;

	currentPidQ.prevError=0;
	currentPidQ.prevOutput=0;
	currentPidQ.prevIntegral=0;
	currentPidQ.prevTimestamp=0;

	currentPidD.kp=0.5;
	currentPidD.ki=0;
	currentPidD.kd=0;
	currentPidD.outputRamp=0;

	currentPidD.prevError=0;
	currentPidD.prevOutput=0;
	currentPidD.prevIntegral=0;
	currentPidD.prevTimestamp=0;
}

float PIDoperator(PIDController* pid,float error)
{
	unsigned long nowUs;
	float dt;
	float proportional,integral,derivative,output;
	float outputRate;

	nowUs = SysTick->VAL;
	if(nowUs<pid->prevTimestamp)dt = (float)(pid->prevTimestamp - nowUs)/9*1e-6f;
	else
		dt = (float)(0xFFFFFF - nowUs + pid->prevTimestamp)/9*1e-6f;
	pid->prevTimestamp = nowUs;
	if(dt == 0 || dt > 0.5) dt = 1e-3f;

	proportional = pid->kp * error;

	integral = pid->prevIntegral + pid->ki*dt*0.5f*(error + pid->prevError);

	integral = _constrain(integral, -pid->limit, pid->limit);

	derivative = pid->kd*(error - pid->prevError)/dt;

	output = proportional + integral + derivative;

	output = _constrain(output, -pid->limit, pid->limit);

	if(pid->outputRamp > 0)
	{

		outputRate = (output - pid->prevOutput)/dt;
		if(outputRate > pid->outputRamp)output = pid->prevOutput + pid->outputRamp*dt;
		else if(outputRate < -pid->outputRamp)output = pid->prevOutput - pid->outputRamp*dt;
	}

	pid->prevIntegral = integral;
	pid->prevOutput = output;
	pid->prevError = error;

	return output;
}

float PID_ctr(PIDController* pid,float error)
{
	static float lastError = 0,errorSum = 0;
	errorSum += error;

	float result = pid->kp * error + pid->kd * (error - lastError) + pid->ki * errorSum;
	lastError = error;
	return result;
}

float PID_ctr_speed(PIDController* pid,float currentError)
{
	static float prevError1 = 0.0f;
	static float prevError2 = 0.0f;
	static float delta = 0;

	delta +=
			pid->kp * (currentError - prevError1)
			+ pid->ki * currentError
			+ pid->kd * (currentError - 2*prevError1 + prevError2);

	prevError2 = prevError1;
	prevError1 = currentError;

	return delta;
}
