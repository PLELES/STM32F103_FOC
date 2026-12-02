#ifndef SIMPLE_FOC_CONFIG_H
#define SIMPLE_FOC_CONFIG_H

/* 母线电压，单位：伏，必须与驱动板的实际供电一致且大于零。 */
#define SUPPLY_VOLTAGE 12.0f

/* 标定参数：按实际电机调整，当前只标定零偏，不检测极对数和方向。 */
#define ALIGN_VOLTAGE 1.0f
#define ALIGN_TIME_MS 1000U
#define ALIGN_DRIVER_WAIT_MS 20U
#define ALIGN_SAMPLE_COUNT 32U
#define ALIGN_SAMPLE_INTERVAL_MS 2U

/* 圆周率及常用电角度，单位：弧度。 */
#define PI 3.14159265359f
#define _2PI (2.0f * PI)
#define PI_2 (0.5f * PI)
#define _3PI_2 (1.5f * PI)
#define PI_3 (PI / 3.0f)
#define PI_6 (PI / 6.0f)

/* 坐标变换使用的常数。 */
#define HALF 0.5f
#define SQRT3 1.73205080757f
#define SQRT3_2 (HALF * SQRT3)
#define INV_SQRT3 (1.0f / SQRT3)

/* 角度单位换算。 */
#define DEG_TO_RAD (PI / 180.0f)
#define RAD_TO_DEG (180.0f / PI)

/* 参数应为数值或变量，避免传入带自增等副作用的表达式。 */
#define constrain(value, low, high) \
    ((value) < (low) ? (low) : ((value) > (high) ? (high) : (value)))

#endif /* 数学常量配置结束 */
