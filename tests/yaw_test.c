/* Host test: compile this file alone with application and components/controller
 * on the include path. Build again with -DTEST_GYRO for optional features. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "yaw_control.h"
#ifdef TEST_GYRO
#undef YAW_GYRO_SIGN
#undef YAW_SPIN_SCALE
#undef YAW_FRIC_CMD
#undef YAW_FRIC_RAMP
#undef YAW_NOTCH_HZ
#undef YAW_LOWPASS_HZ
#define YAW_GYRO_SIGN 1
#define YAW_SPIN_SCALE 1.0f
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
    yaw_sample_t in = {1, 100, 3.13f, 0, 1};
    unsigned i;
    pos.Kp = YAW_POS_KP;
    pos.max_out = YAW_RATE_LIMIT;
    rate.Kp = 100;
    rate.max_out = YAW_OUT_LIMIT;
    assert(yaw_stick_rate(4, 5) == 0 && yaw_stick_rate(660,5) == 5);
    yaw_step(&s,&pos,&rate,&in,100,0,0,0);
    assert(s.active && !s.output);
    in.yaw = -3.13f;
    in.ms += 10;
    in.frame++;
    yaw_step(&s,&pos,&rate,&in,111,0,0,0);
    assert(s.lead < -0.02f && s.lead > -0.024f);
    assert(s.updates == 1 && s.period_ms == 10);
    yaw_step(&s,&pos,&rate,&in,114,5,0,4);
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
        yaw_step(&s,&pos,&rate,&in,in.ms,5,4,0);
        yaw_step(&s,&pos,&rate,&in,in.ms+3,5,4,0);
        assert(fabsf(s.output)<=YAW_OUT_LIMIT && fabsf(s.lead)<=YAW_LEAD_LIMIT);
    }
    assert(s.updates == 1001 && s.period_ms == 8 && s.missed == 0);
#ifdef TEST_GYRO
    assert(s.friction > 49 && fabsf(s.output-rate.out-s.friction)<0.1f);
#else
    assert(s.friction == 0 && s.output == rate.out);
#endif
    yaw_step(&s,&pos,&rate,&in,in.ms+50,5,4,0);
    assert(!s.active && !s.output && !s.stick && !s.base && !rate.out);
    in.ms=0xfffffffbu;
    in.frame=0xffffffffu;
    yaw_step(&s,&pos,&rate,&in,in.ms,0,0,0);
    assert(s.active && !s.output);
    in.ms += 10;
    in.frame += 2;
    yaw_step(&s,&pos,&rate,&in,in.ms,0,0,0);
    assert(s.period_ms == 10 && s.missed == 1);
    in.yaw=NAN;
    yaw_step(&s,&pos,&rate,&in,in.ms,0,0,0);
    assert(!s.active && !s.output);
    puts("yaw tests passed");
    return 0;
}
