#ifndef FOCMOTOR_H
#define FOCMOTOR_H

#include "foc_utils.h"

typedef enum
{
	Type_torque,
	Type_velocity,
	Type_angle,
	Type_velocity_openloop,
	Type_angle_openloop
} MotionControlType;

typedef enum
{
	Type_voltage,
	Type_dc_current,
	Type_foc_current
} TorqueControlType;

extern TorqueControlType torqueController;
extern MotionControlType controller;

extern float shaftAngle;
extern float electricalAngle;
extern float shaftVelocity;
extern float currentTarget;
extern float shaftVelocityTarget;
extern float shaftAngleTarget;
extern float addAngle;
extern float lastAddAngle;
extern DQVoltage_s voltage;
extern DQCurrent_s current;

extern float zeroElectricAngle;

float getShaftAngle(void);
float getElectricalAngle(void);

#endif
