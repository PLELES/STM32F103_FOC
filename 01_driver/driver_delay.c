#include "driver_delay.h"
#include "main.h"

void delayMs(uint32_t milliseconds)
{
    if (milliseconds != 0U) HAL_Delay(milliseconds);
}

void delayUs(uint32_t microseconds)
{
    uint32_t chunk, cycles, started;
    if (microseconds == 0U) return;

    /* 不清零计数器，避免破坏其他模块使用的时间基准。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    while (microseconds != 0U)
    {
        chunk = microseconds > DELAY_US_CHUNK ? DELAY_US_CHUNK : microseconds;
        /* 向上取整为时钟周期，并分段避免长延时跨越计数器整圈。 */
        cycles = (uint32_t)(((uint64_t)chunk * SystemCoreClock +
                            DELAY_US_PER_SECOND - 1U) / DELAY_US_PER_SECOND);
        started = DWT->CYCCNT;
        while ((uint32_t)(DWT->CYCCNT - started) < cycles)
        {
            __NOP();
        }
        microseconds -= chunk;
    }
}
