#include <assert.h>
#include <stdio.h>
#include "chassis_headless.h"

static void check(float vx, float vy, float yaw, float expected_x, float expected_y)
{
    float x, y;
    chassis_headless_xy(vx, vy, yaw, &x, &y);
    assert(fabsf(x - expected_x) < 0.00001f);
    assert(fabsf(y - expected_y) < 0.00001f);
}

static void check_spin(float vx, float vy, float yaw)
{
    /* Keep the previous lateral vector, reverse the previous forward vector. */
    const float expected_angle = atan2f(-vy, vx) + yaw;
    const float magnitude = sqrtf(vx * vx + vy * vy);
    float x, y;
    chassis_spin_xy(vx, vy, yaw, &x, &y);
    assert(fabsf(x - magnitude * cosf(expected_angle)) < 0.00001f);
    assert(fabsf(y - magnitude * sinf(expected_angle)) < 0.00001f);
}

int main(void)
{
    const float pi = 3.14159265359f;
    int i;
    check(0, -1, 0, -1, 0);
    check(1, 0, 0, 0, -1);
    check(0, -1, pi/2, 0, 1);
    check(0, -1, 3*pi/2, 0, -1);
    check(0, -1, pi, 1, 0);
    check(1, 0, pi/2, -1, 0);
    check(0, 0, pi/3, 0, 0);
    for (i = 0; i < 8192; ++i)
    {
        float yaw = i * (2*pi / 8192);
        float x, y;
        chassis_headless_xy(2, -3, yaw, &x, &y);
        assert(fabsf(x*x + y*y - 13) < 0.00001f);
        check(2, -3, yaw - 2*pi, x, y);
        check_spin(0, -1, yaw);
        check_spin(1, 0, yaw);
        check_spin(0, 1, yaw);
        check_spin(-1, 0, yaw);
        check_spin(2, -3, yaw);
        check_spin(0, 0, yaw);
    }
    puts("Headless and spin: cardinal directions, diagonals and 8192 encoder positions passed.");
    return 0;
}
