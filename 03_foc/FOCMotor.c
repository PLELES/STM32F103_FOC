#include "MyProject.h"

float shaftAngle;
float electricalAngle;
float shaftVelocity;
float currentTarget;
float shaftVelocityTarget;
float shaftAngleTarget;
float addAngle = 0;
float lastAddAngle = 0;
DQVoltage_s voltage;
DQCurrent_s current;

TorqueControlType torqueController;
MotionControlType controller;

float sensorOffset=0;
float zeroElectricAngle;

float getShaftAngle(void)
{

  return sensorDirection*as5600GetAngle() - sensorOffset;
}

float getElectricalAngle(void)
{
  return _normalizeAngle((shaftAngle + sensorOffset) * polePairs - zeroElectricAngle);
}
