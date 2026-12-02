#ifndef SIMPLE_FOC_H
#define SIMPLE_FOC_H

#include <math.h>
#include <stdbool.h>
#include "main.h"
#include "simpleFOC_config.h"

extern float elAngleOffset;
/* 方向只接受 +1 或 -1，极对数必须大于零。 */
extern int8_t motorDR;
extern uint8_t motorPP;
extern bool sensorAligned;

float normalizeAngle(float angle);
/* 返回当前电角度，单位：弧度；读取失败返回 -1。 */
float getElectricAngle(void);
/* 仅在主循环中显式调用，三路 PWM 须已启动，传感器须已初始化。
 * 函数会使能电机并产生对齐动作，结束或失败均关闭使能。
 * 返回 true 表示完成读数和零偏计算，不代表已验证极对数或对齐精度。 */
bool alignSensor(void);

void parkInverse(float uq, float ud, float elAngle, float *uAlpha, float *uBeta);
void clarkeInverse(float uAlpha, float uBeta, float *ua, float *ub, float *uc);
void setTorque(float uq, float ud, float elAngle);
/* 输入单位为伏，内部加入半母线偏移；三相输入均为零时输出占空比均为 50%。 */
void setPWM(float ua, float ub, float uc);

#endif /* 自编电机控制接口结束 */
