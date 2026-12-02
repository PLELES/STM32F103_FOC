#ifndef PID_H
#define PID_H

typedef struct
{
    float kp;
    float ki;
    float kd;
    float outputRamp;
    float limit;
    float prevError;
    float prevOutput;
    float prevIntegral;
    unsigned long prevTimestamp;
} PIDController;

extern PIDController  currentPidQ,currentPidD,velocityPid,anglePid;

void PID_init(void);
float PIDoperator(PIDController* pid,float error);
float PID_ctr(PIDController* pid,float error);
float PID_ctr_speed(PIDController* pid,float currentError);

#endif
