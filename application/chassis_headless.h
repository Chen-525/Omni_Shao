#ifndef CHASSIS_HEADLESS_H
#define CHASSIS_HEADLESS_H

#include <math.h>

/* Input is the existing (ch2, -ch3) stick pair. Preserve the -90 degree
 * mounting offset, then compensate relative encoder yaw with -yaw.
 * At yaw=0, forward maps to -X and right maps to -Y. */
static inline void chassis_headless_xy(float vx, float vy, float yaw,
                                       float *x, float *y)
{
    const float c = cosf(yaw);
    const float s = sinf(yaw);
    *x = vy * c - vx * s;
    *y = -vx * c - vy * s;
}

/* Spin input is (right, -forward). Reverse only the longitudinal axis
 * before rotating, so lateral motion is unchanged at every encoder angle. */
static inline void chassis_spin_xy(float vx, float vy, float yaw,
                                   float *x, float *y)
{
    const float c = cosf(yaw);
    const float s = sinf(yaw);
    *x = vx * c + vy * s;
    *y = vx * s - vy * c;
}

#endif
