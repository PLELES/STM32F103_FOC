#ifndef MY_PROJECT_H
#define MY_PROJECT_H

#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include "main.h"

#include "foc_utils.h"
#include "FOCMotor.h"
#include "BLDCMotor.h"
#include "pid.h"
#include "lowpass_filter.h"
#include "driver_as5600.h"
#include "InlineCurrentSense.h"
#include "CurrentSense.h"

static inline void user_delay(uint32_t milliseconds)
{
    HAL_Delay(milliseconds);
}

#endif
