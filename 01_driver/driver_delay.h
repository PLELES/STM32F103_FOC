#ifndef DRIVER_DELAY_H
#define DRIVER_DELAY_H

#include <stdint.h>

#define DELAY_US_PER_SECOND 1000000U
#define DELAY_US_CHUNK 1000U

/* 系统时钟及 HAL 初始化后调用；毫秒延时依赖滴答中断。 */
void delayMs(uint32_t milliseconds);
/* 使用 Cortex-M3 内核计数器忙等待，不修改滴答定时器或外设定时器。
 * 中断执行时间会使实际等待时间延长，不用于严格波形时序。 */
void delayUs(uint32_t microseconds);

#endif /* 延时驱动头文件结束 */
