#ifndef INLINE_CS_LIB_H
#define INLINE_CS_LIB_H

#include "foc_utils.h" 

/* 当前单电机使用 PB0、PB1，分别对应注入组的第一、第二通道。 */
#define CURRENT_ADC_CHANNEL_A 8
#define CURRENT_ADC_CHANNEL_B 9
#define CURRENT_ADC_REFERENCE_VOLTAGE 3.3f
#define CURRENT_ADC_MAX_VALUE 4095.0f


/******************************************************************************/
void InlineCurrentSense(float _shunt_resistor, float _gain, int _pinA, int _pinB, int _pinC);
void InlineCurrentSense_Init(void);
PhaseCurrent_s getPhaseCurrents(void);
/******************************************************************************/


#endif

