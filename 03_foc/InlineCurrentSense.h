#ifndef INLINE_CS_LIB_H
#define INLINE_CS_LIB_H

#include "foc_utils.h"

#define CURRENT_ADC_CHANNEL_A 8
#define CURRENT_ADC_CHANNEL_B 9
#define CURRENT_ADC_REFERENCE_VOLTAGE 3.3f
#define CURRENT_ADC_MAX_VALUE 4095.0f

void InlineCurrentSense(float shuntResistor, float gain, int phasePinA, int phasePinB, int phasePinC);
void InlineCurrentSense_Init(void);
PhaseCurrent_s getPhaseCurrents(void);

#endif
