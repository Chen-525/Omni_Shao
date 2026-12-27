#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "startup_guard.h"

int main(void)
{
    const float pi = 3.14159265358979323846f;
    const float tick = 2.0f * pi / 8192.0f;
    int i;
    uint8_t count = 0;
    for (i = 0; i < 8192; ++i)
    {
        int offset = (i - 55 + 8192) % 8192;
        int shortest = offset > 4096 ? offset - 8192 : offset;
        float err = chassis_follow_angle(offset * tick);
        assert(fabsf(err - shortest * tick) < 1e-6f);
        assert(fabsf(err) <= pi);
    }
    for (i = 0; i < 500; ++i)
        count = rc_guard_next(count, 1, 0);
    assert(count == 0);
    count = rc_guard_next(count, 1, 1);
    count = rc_guard_next(count, 1, 1);
    assert(count < RC_SAFE_FRAMES);
    assert(rc_guard_next(count, 1, 0) == 0);
    assert(rc_guard_next(count, 0, 1) == 0);
    count = rc_guard_next(count, 1, 1);
    assert(count == RC_SAFE_FRAMES);
    assert(rc_guard_next(count, 1, 0) == RC_SAFE_FRAMES);
    count = rc_guard_next(count, 0, 0);
    assert(rc_guard_next(count, 1, 0) == 0);
    puts("PASS: all 8192 positions, startup, interrupted confirmation, invalid frame and reconnect");
    return 0;
}
