#ifndef BLDCMotor_H
#define BLDCMotor_H

typedef enum
{
    CW      = 1,
    CCW     = -1,
    UNKNOWN = 0
} Direction;

extern long sensorDirection;
extern float supplyVoltage;
extern float voltageLimit;
extern float alignVoltage;
extern int  polePairs;
extern unsigned long openLoopTimestamp;
extern float velocityLimit;
extern float currentLimit;
extern float target;

void Motor_init(void);
void Motor_initFOC(float zeroElectricOffset, Direction sensorDir);
void loopFOC(void);
void move(float newTarget);
void setPhaseVoltage(float uq, float ud, float angleEl);
float Speed_compute(float angle,uint8_t reset);

#endif
