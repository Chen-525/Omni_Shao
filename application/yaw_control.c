#include "yaw_control.h"
#include <math.h>
#include <string.h>

#define YAW_PI 3.14159265f

static float clip(float x, float limit)
{
    return x > limit ? limit : (x < -limit ? -limit : x);
}

static float dead(float x, float width)
{
    return x - clip(x, width);
}

static float wrap(float x)
{
    if (x > YAW_PI) x -= 2.0f * YAW_PI;
    if (x < -YAW_PI) x += 2.0f * YAW_PI;
    return x;
}

float yaw_stick_rate(float channel, float max_rate)
{
    float u = dead(clip(channel, 660.0f), YAW_RC_DEAD) / (660.0f - YAW_RC_DEAD);
    return max_rate * u * (1.0f - YAW_RC_EXPO + YAW_RC_EXPO * u * u);
}

/* Coefficients for the fixed output cadence, never the sensor cadence. */
static void configure(yaw_filter_t *f, float hz, float q, int notch)
{
    float w, c, a, k;
    f->b0 = 1.0f;
    if (hz <= 0 || hz >= 500.0f / YAW_TASK_MS || q <= 0) return;
    w = 2.0f * YAW_PI * hz * YAW_TASK_MS * 0.001f;
    c = cosf(w);
    a = sinf(w) / (2.0f * q);
    k = 1.0f / (1.0f + a);
    f->a1 = -2.0f * c * k;
    f->a2 = (1.0f - a) * k;
    f->b0 = f->b2 = notch ? k : 0.5f * (1.0f - c) * k;
    f->b1 = notch ? f->a1 : 2.0f * f->b0;
}

static float filter(yaw_filter_t *f, float x)
{
    float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;
    return y;
}

void yaw_reset(yaw_state_t *s, pid_type_def *pos, pid_type_def *rate)
{
    memset(s, 0, sizeof(*s));
    PID_clear(pos);
    PID_clear(rate);
}

/* Scale I and D relative to the original 3 ms tuning. */
static float step_pid(pid_type_def *p, float err, float dt, int integrate)
{
    float scale = dt / 0.003f;
    p->error[1] = p->error[0];
    p->error[0] = err;
    p->Pout = p->Kp * err;
    p->Iout = integrate ? clip(p->Iout + p->Ki * err * scale, p->max_iout) : 0;
    p->Dout = p->Kd * (err - p->error[1]) / scale;
    p->out = clip(p->Pout + p->Iout + p->Dout, p->max_out);
    return p->out;
}

void yaw_step(yaw_state_t *s, pid_type_def *pos, pid_type_def *rate,
              const yaw_sample_t *in, uint32_t now, float stick_rate,
              float base_cmd, float motor_rate)
{
    float dt, err, relative, raw;
    const float tick = YAW_TASK_MS * 0.001f;
#if YAW_GYRO_SIGN != 0
    if (rate->Kp <= 0) { yaw_reset(s, pos, rate); return; }
#endif
    if (!in->valid || now - in->ms >= YAW_IMU_TIMEOUT_MS ||
        !(fabsf(in->yaw) <= 2.0f * YAW_PI && fabsf(in->gyro_z) < 1000.0f))
    {
        yaw_reset(s, pos, rate);
        return;
    }
    if (!s->active || in->ms - s->ms >= YAW_IMU_TIMEOUT_MS)
    {
        yaw_reset(s, pos, rate);
        configure(&s->notch, YAW_NOTCH_HZ, YAW_NOTCH_Q, 1);
        configure(&s->lowpass, YAW_LOWPASS_HZ, 0.70710678f, 0);
        s->target = wrap(in->yaw);
        s->frame = in->frame;
        s->ms = in->ms;
        s->active = 1;
        return;
    }
    if (in->frame != s->frame && in->ms != s->ms)
    {
        s->missed += in->frame - s->frame - 1U;
        s->period_ms = in->ms - s->ms;
        s->frame = in->frame;
        s->ms = in->ms;
        ++s->updates;
        dt = s->period_ms * 0.001f;
        s->stick += dt / (YAW_RC_TAU + dt) * (stick_rate - s->stick);
        if (stick_rate == 0 && fabsf(s->stick) < 0.001f) s->stick = 0;
        pos->fdb = wrap(in->yaw);
        s->lead = err = clip(wrap(s->target - pos->fdb + s->stick * dt), YAW_LEAD_LIMIT);
        pos->set = s->target = wrap(pos->fdb + err);
        err = dead(err, YAW_ANGLE_DEAD);
        s->rate_set = clip(step_pid(pos, err, dt, fabsf(err) <= YAW_POS_I_ZONE)
                           + YAW_RC_FF * s->stick, YAW_RATE_LIMIT);
#if YAW_GYRO_SIGN != 0
        rate->fdb = s->feedback = YAW_GYRO_SIGN * in->gyro_z;
        rate->set = s->rate_set;
        step_pid(rate, rate->set - rate->fdb, dt, 1);
#endif
    }

    /* Only the motor measures motion relative to the chassis. */
    s->base += tick / (YAW_SPIN_TAU + tick) * (base_cmd * YAW_SPIN_SCALE - s->base);
    relative = dead(s->base, YAW_SPIN_DEAD);
#if YAW_GYRO_SIGN == 0
    rate->set = s->rate_set - relative;
    rate->fdb = s->feedback = motor_rate;
    step_pid(rate, rate->set - rate->fdb, tick, 1);
    if (fabsf(rate->error[0]) <= YAW_MOTOR_RATE_DEAD) rate->out = 0;
#else
    (void)motor_rate;
#endif
    s->friction = 0;
    if (YAW_FRIC_RAMP > 0.0f)
        s->friction = YAW_FRIC_CMD * clip((s->stick - relative) / fmaxf(YAW_FRIC_RAMP, 0.0001f), 1.0f);
    raw = clip(rate->out + s->friction, YAW_OUT_LIMIT);
    s->output = clip(filter(&s->lowpass, filter(&s->notch, raw)), YAW_OUT_LIMIT);
}
