#ifndef DRIVER_AS5600_H
#define DRIVER_AS5600_H

#include <stdint.h>

/* AS5600 的七位地址为 0x36，HAL 接口要求左移一位。 */
#define AS5600_DEVICE_ADDRESS ((uint16_t)(0x36U << 1))
/* 原始角度的高、低字节分别位于 0x0C、0x0D。 */
#define AS5600_RAW_ANGLE_HIGH 0x0CU
/* 单次通信超时时间，单位：毫秒。 */
#define AS5600_TIMEOUT_MS 5U
/* 十二位角度原始值转换为弧度的系数。 */
#define AS5600_COUNTS_PER_TURN 4096
#define AS5600_HALF_TURN_COUNTS (AS5600_COUNTS_PER_TURN / 2)
#define AS5600_RADIANS_PER_COUNT (6.28318530718f / (float)AS5600_COUNTS_PER_TURN)

#ifdef __cplusplus
extern "C" {
#endif

/* 在 MX_I2C2_Init() 后调用；设备应答返回 1，否则返回 0。
 * 仅检查通信，不检查磁铁对准情况及磁场强度。 */
uint8_t as5600Init(void);

/* 最近一次角度读取是否成功：1 为成功，0 为失败或尚未读取。 */
extern volatile uint8_t as5600_angle_valid;

/* 阻塞读取单圈机械角，单位：弧度，范围：[0, 2π)。
 * 通信失败返回 -1.0f，使用前应检查返回值是否大于等于零。
 * 不进行零点校准、方向修正或多圈累计。
 * 在主循环中调用，不要放入高优先级电机控制中断。 */
float as5600GetRawAngle(void);

/* 获取带正负的累计机械角，单位：弧度。
 * 初始化后的首次有效读取为零点，原始计数增加方向为正方向。
 * 两个角度接口共享累计状态，每次成功读取均更新累计值。
 * 相邻有效读取之间的转动必须小于半圈；断电后不保存圈数。
 * 读取失败时保持上次累计值，通过 as5600_angle_valid 判断是否有效。
 * 重新调用 as5600Init() 会清除累计状态；两个接口均在同一主循环调用。 */
float as5600GetShaftAngle(void);

#ifdef __cplusplus
}
#endif

#endif /* AS5600 驱动头文件结束 */
