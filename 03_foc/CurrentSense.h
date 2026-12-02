#ifndef CURRENTSENSE_H
#define CURRENTSENSE_H

#include "foc_utils.h"

float getDCCurrent(float motorElectricalAngle);
DQCurrent_s getFOCCurrents(float angleEl);

#endif
