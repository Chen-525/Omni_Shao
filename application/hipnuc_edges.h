#ifndef HIPNUC_EDGES_H
#define HIPNUC_EDGES_H

#include <stdint.h>
#include "hipnuc_config.h"

/* 低波特率降低计数频率，确保一个字节小于计数器半周期。
 * 相对起始位计算边沿位置，避免逐位取整累积误差。
 * 用定点乘法替代中断内浮点运算，16 位计数器回绕时按无符号差值计算。 */
#define HIPNUC_CAPTURE_HZ ((HIPNUC_BAUD_RATE < 19200U) ? 21000000U : 42000000U)
#define HIPNUC_BIT_SCALE ((uint32_t)((1048576ULL * HIPNUC_BAUD_RATE + HIPNUC_CAPTURE_HZ / 2U) / HIPNUC_CAPTURE_HZ))
#define HIPNUC_STOP_TICKS ((19U * HIPNUC_CAPTURE_HZ + HIPNUC_BAUD_RATE) / (2U * HIPNUC_BAUD_RATE))

typedef struct {
    uint16_t start;
    uint16_t bits;
    uint8_t active;
} hipnuc_decoder_t;

#ifdef __cplusplus
#define HIPNUC_INLINE static constexpr
#else
#define HIPNUC_INLINE static inline
#endif

/* 返回 0 表示等待，1 表示收齐字节，-1 表示停止位错误。 */
HIPNUC_INLINE int hipnuc_finish(hipnuc_decoder_t *d, uint8_t *byte)
{
    d->active = 0;
    *byte = (uint8_t)d->bits;
    return (d->bits & 0x100U) ? 1 : -1;
}

HIPNUC_INLINE int hipnuc_edge(hipnuc_decoder_t *d, uint16_t stamp, uint8_t *byte)
{
    int result = 0;
    if (d->active)
    {
        uint16_t elapsed = (uint16_t)(stamp - d->start);
        if (elapsed < HIPNUC_STOP_TICKS)
        {
            /* 起始位为低。每次跳变翻转该位及后续所有位，最低位先到。 */
            uint32_t bit = (elapsed * HIPNUC_BIT_SCALE + 524288U) >> 20;
            if (bit < 1U || bit > 9U)
            {
                d->active = 0;
                return -1;
            }
            d->bits ^= (uint16_t)(0x1FFU << (bit - 1U));
            return 0;
        }
        result = hipnuc_finish(d, byte);
    }
    d->start = stamp;
    d->active = 1;
    d->bits = 0;
    return result;
}
#undef HIPNUC_INLINE
#endif
