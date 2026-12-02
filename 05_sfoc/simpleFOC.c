#include "simpleFOC.h"
#include "driver_as5600.h"
#include "driver_delay.h"
extern TIM_HandleTypeDef htim2;
float elAngleOffset = 0.0f;
int8_t motorDR = 1;
uint8_t motorPP = 7;
bool sensorAligned = false;

float normalizeAngle(float angle)
{
  float a = fmodf(angle, _2PI);
  return a >= 0.0f ? a : a + _2PI;
}
 
// 获取电角度
float getElectricAngle(void)
{
    float angle = as5600GetRawAngle();
    if (!as5600_angle_valid || angle < 0.0f) return -1.0f;
    return normalizeAngle((float)motorDR * motorPP * angle - elAngleOffset);
}
void enableMotor(bool enable)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin,(enable ? GPIO_PIN_SET :GPIO_PIN_RESET));
}
bool alignSensor(void)
{
    float angle, sinSum = 0.0f, cosSum = 0.0f;
    uint32_t sample;
    bool success = false;

    sensorAligned = false;
    enableMotor(0);
    if (motorPP == 0U || (motorDR != 1 && motorDR != -1) ||
        !(SUPPLY_VOLTAGE > 0.0f) || !(ALIGN_VOLTAGE > 0.0f) ||
        ALIGN_VOLTAGE > SUPPLY_VOLTAGE * HALF || ALIGN_SAMPLE_COUNT == 0U)
        return false;
    /* 外设由主程序初始化，标定前检查计数器及三路输出已开启。 */
    if ((htim2.Instance->CR1 & TIM_CR1_CEN) == 0U ||
        (htim2.Instance->CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E)) !=
        (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E))
        return false;
    angle = as5600GetRawAngle();
    if (!as5600_angle_valid || angle < 0.0f) return false;

    /* 先加载零线电压，避免以旧的占空比使能驱动。 */
    setTorque(0.0f, 0.0f, _3PI_2);
    HAL_TIM_GenerateEvent(&htim2, TIM_EVENTSOURCE_UPDATE);
    enableMotor(1);
    delayMs(ALIGN_DRIVER_WAIT_MS);
    /* 此时磁场沿 α 轴正方向，对齐后转子电角度为零。 */
    setTorque(ALIGN_VOLTAGE, 0.0f, _3PI_2);
    delayMs(ALIGN_TIME_MS);
    for (sample = 0; sample < ALIGN_SAMPLE_COUNT; ++sample)
    {
        angle = as5600GetRawAngle();
        if (!as5600_angle_valid || angle < 0.0f) goto finish;
        angle = normalizeAngle((float)motorDR * motorPP * angle);
        sinSum += sinf(angle);
        cosSum += cosf(angle);
        delayMs(ALIGN_SAMPLE_INTERVAL_MS);
    }
    /* 检查样本集中程度；圆周平均避免零点附近普通平均的错误。 */
    if (sinSum * sinSum + cosSum * cosSum <
        HALF * (float)ALIGN_SAMPLE_COUNT * (float)ALIGN_SAMPLE_COUNT)
        goto finish;
    elAngleOffset = normalizeAngle(atan2f(sinSum, cosSum));
    success = true;

finish:
    /* 失败时保留原偏移；不论成功失败，结束后均关闭驱动。 */
    setTorque(0.0f, 0.0f, _3PI_2);
    enableMotor(0);
    sensorAligned = success;
    return success;
}

// 反 Park 变换
void parkInverse(float Uq, float Ud,float elAngle,
                 float *Ualpha, float *Ubeta)
{
    float cosAngle = cosf(elAngle);
    float sinAngle = sinf(elAngle);

    *Ualpha = Ud * cosAngle - Uq * sinAngle;
    *Ubeta  = Ud * sinAngle + Uq * cosAngle;
}

// 反 Clarke 变换
void clarkeInverse(float Ualpha, float Ubeta,
                   float *Ua, float *Ub, float *Uc)
{
    *Ua = Ualpha;
    *Ub = -HALF * Ualpha + SQRT3_2 * Ubeta;
    *Uc = -HALF * Ualpha - SQRT3_2 * Ubeta;
}

void setTorque(float Uq,float Ud,float elAngle)
{
    float Ualpha,Ubeta;
    float Ua,Ub,Uc;
    parkInverse(Uq,Ud,elAngle,&Ualpha,&Ubeta);
    clarkeInverse(Ualpha,Ubeta,&Ua,&Ub,&Uc);
    setPWM(Ua,Ub,Uc);
}

//设置PWM
void setPWM(float ua, float ub, float uc)
{
    /* 输入为逆变换得到的有正负三相电压，仅在此处加入公共中点偏移。 */
    float offset = SUPPLY_VOLTAGE * HALF;
    float dutyA = constrain((ua + offset) / SUPPLY_VOLTAGE, 0.0f, 1.0f);
    float dutyB = constrain((ub + offset) / SUPPLY_VOLTAGE, 0.0f, 1.0f);
    float dutyC = constrain((uc + offset) / SUPPLY_VOLTAGE, 0.0f, 1.0f);

    /* 当前为中心对齐模式，使用 ARR 将占空比换算为比较值。 */
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim2);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1,(uint32_t)(dutyA * period));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2,(uint32_t)(dutyB * period));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3,(uint32_t)(dutyC * period));
}
