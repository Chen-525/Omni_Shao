/* Host test: compile this file alone with application and components/controller
 * on the include path. Build again with -DTEST_GYRO for optional features. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "yaw_control.h"
#ifdef TEST_GYRO
#undef YAW_GYRO_SIGN
#undef YAW_FRIC_CMD
#undef YAW_FRIC_RAMP
#undef YAW_NOTCH_HZ
#undef YAW_LOWPASS_HZ
#define YAW_GYRO_SIGN 1
#define YAW_FRIC_CMD 50.0f
#define YAW_FRIC_RAMP 0.4f
#define YAW_NOTCH_HZ 35.0f
#define YAW_LOWPASS_HZ 18.0f
#endif
#include "../application/yaw_control.c"

void PID_clear(pid_type_def *p)
{
    p->error[0] = p->out = p->Iout = p->Dout = p->Pout = 0;
}

int main(void)
{
    yaw_state_t s = {0};
    pid_type_def pos = {0}, rate = {0};
    yaw_sample_t in = {1, 100, 3.13f, 0, 1, 0};
    unsigned i;
    pos.Kp = YAW_POS_KP;
    pos.max_out = YAW_RATE_LIMIT;
    rate.Kp = 100;
    rate.max_out = YAW_OUT_LIMIT;
    assert(yaw_stick_rate(4, 5) == 0 && yaw_stick_rate(660,5) == 5);
    yaw_step(&s,&pos,&rate,&in,100,0,0);
    assert(s.active && !s.output);
    in.yaw = -3.13f;
    in.ms += 10;
    in.frame++;
    yaw_step(&s,&pos,&rate,&in,111,0,0);
    assert(s.lead < -0.02f && s.lead > -0.024f);
    assert(s.updates == 1 && s.period_ms == 10);
    yaw_step(&s,&pos,&rate,&in,114,5,4);
    assert(s.updates == 1 && s.stick == 0);
#ifdef TEST_GYRO
    assert(rate.fdb == 0);
#else
    assert(rate.fdb == 4 && s.output < 0);
#endif
    for (i=0; i<1000; i++)
    {
        in.ms += 8;
        in.frame++;
        yaw_step(&s,&pos,&rate,&in,in.ms,5,0);
        yaw_step(&s,&pos,&rate,&in,in.ms+3,5,0);
        assert(fabsf(s.output)<=YAW_OUT_LIMIT && fabsf(s.lead)<=YAW_LEAD_LIMIT);
    }
    assert(s.updates == 1001 && s.period_ms == 8 && s.missed == 0);
#ifdef TEST_GYRO
    assert(s.friction > 49 && fabsf(s.output-rate.out-s.friction)<0.1f);
#else
    assert(s.friction == 0 && s.output == rate.out);
#endif
    yaw_step(&s,&pos,&rate,&in,in.ms+50,5,0);
    assert(!s.active && !s.output && !s.stick && !s.base && !rate.out);
    in.ms=0xfffffffbu;
    in.frame=0xffffffffu;
    yaw_step(&s,&pos,&rate,&in,in.ms,0,0);
    assert(s.active && !s.output);
    in.ms += 10;
    in.frame += 2;
    yaw_step(&s,&pos,&rate,&in,in.ms,0,0);
    assert(s.period_ms == 10 && s.missed == 1);
    in.yaw=NAN;
    yaw_step(&s,&pos,&rate,&in,in.ms,0,0);
    assert(!s.active && !s.output);
    /* Chassis spins under a stationary gimbal, crossing encoder zero. */
    in.spinning = 1;
    in.yaw = 3.12f;
    in.gyro_z = 0;
    yaw_step(&s,&pos,&rate,&in,in.ms,0,0);
    for (i=0; i<400; ++i)
    {
        float v = i<200 ? 6.28f : -4.0f;
        in.ms += 10;
        ++in.frame;
        /* Gimbal holds world heading. Motor counters chassis rotation. */
        yaw_step(&s,&pos,&rate,&in,in.ms,0,-v);
        assert(s.target == 3.12f);
        if (i==199 || i==399)
        {
            assert(fabsf(rate.fdb)<0.01f);
#ifndef TEST_GYRO
            assert(fabsf(rate.set)<0.06f);
#endif
        }
    }
    /* If the chassis physically carries the gimbal, gyro sees the chassis
     * rate and the relative motor rate is zero. Feedforward has same sign. */
    in.gyro_z = 6.28f;
    for (i=0; i<40; ++i)
    {
        in.yaw = wrap(in.yaw + 0.0628f);
        in.ms += 10;
        ++in.frame;
        yaw_step(&s,&pos,&rate,&in,in.ms,0,0);
    }
    assert(s.target == 3.12f && s.rate_set < 0);
    assert(fabsf(rate.fdb-YAW_SPIN_GYRO_SIGN*6.28f) < 0.01f);
    assert(s.release_active && fabsf(s.release_damp + YAW_SPIN_RELEASE_DAMP * 6.28f) < 0.01f);
    assert(fabsf(rate.Dout + (YAW_SPIN_SAME_DIR_DAMP + YAW_SPIN_RELEASE_DAMP) * 6.28f) < 0.01f);
    assert(rate.out < 0);
    /* 摇杆仍在给运动指令时只保留常规方向阻尼，不触发松杆制动。 */
    in.ms += 10;
    ++in.frame;
    yaw_step(&s,&pos,&rate,&in,in.ms,1.0f,0);
    assert(!s.release_active && s.release_damp == 0.0f);
    in.gyro_z = -4.0f;
    for (i=0; i<80; ++i)
    {
        in.yaw = wrap(in.yaw - 0.04f);
        in.ms += 10;
        ++in.frame;
        yaw_step(&s,&pos,&rate,&in,in.ms,0,0);
    }
    assert(s.target == 3.12f && s.rate_set > 0);
    assert(fabsf(rate.fdb-YAW_SPIN_GYRO_SIGN*(-4.0f)) < 0.01f);
    assert(!s.release_active && s.release_damp == 0.0f && rate.Dout == 0);
    assert(rate.out > 0);
    /* A disturbance larger than the lead limit cannot drag the setpoint. */
    in.yaw = -2.5f;
    in.ms += 10;
    ++in.frame;
    yaw_step(&s,&pos,&rate,&in,in.ms,0,0);
    assert(s.target == 3.12f && s.lead < -0.6f && s.rate_set < 0);
    in.ms += 10;
    ++in.frame;
    yaw_step(&s,&pos,&rate,&in,in.ms,2,0);
    assert(s.target > 3.12f);
    {
        float held = s.target;
        in.ms += 10;
        ++in.frame;
        yaw_step(&s,&pos,&rate,&in,in.ms,0,0);
        assert(s.target == held && s.stick == 0);
    }
    yaw_step(&s,&pos,&rate,&in,in.ms+50,0,0);
    assert(!s.active && !s.base && !s.output);
    puts("yaw tests passed");
    return 0;
}
