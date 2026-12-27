#ifndef STARTUP_GUARD_H
#define STARTUP_GUARD_H

#include "struct_typedef.h"

#define RC_SAFE_FRAMES 3U

/* Count received frames, never control task iterations. */
static inline uint8_t rc_guard_next(uint8_t count, int healthy, int safe)
{
    if (!healthy) return 0;
    if (count >= RC_SAFE_FRAMES) return RC_SAFE_FRAMES;
    return safe ? (uint8_t)(count + 1U) : 0;
}

/* Input is the zero-referenced encoder angle in [0, 2*pi). */
static inline float chassis_follow_angle(float angle)
{
    const float pi = 3.14159265358979323846f;
    return angle > pi ? angle - 2.0f * pi : angle;
}

#endif
