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

/* 滤波器系数按固定的输出周期计算，不随传感器帧率改变。 */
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

/* 相对原有 3 ms 参数，按实际采样间隔缩放积分项和微分项。 */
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
              float motor_rate)
{
    float dt, err, relative, raw;
    uint8_t new_imu_frame = 0;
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
        new_imu_frame = 1;
        s->missed += in->frame - s->frame - 1U;
        s->period_ms = in->ms - s->ms;
        s->frame = in->frame;
        s->ms = in->ms;
        ++s->updates;
        dt = s->period_ms * 0.001f;
        s->stick += dt / (YAW_RC_TAU + dt) * (stick_rate - s->stick);
        if (stick_rate == 0 && fabsf(s->stick) < 0.001f) s->stick = 0;
        pos->fdb = wrap(in->yaw);
        if (in->spinning)
        {
            float delta = s->stick * dt;
            float offset = wrap(s->target - pos->fdb);
            /* 限制摇杆继续带来的超前量，目标角不随底盘自转移动。 */
            if (stick_rate == 0.0f)
            {
                s->stick = 0.0f;
                delta = 0.0f;
            }
            else if (delta > 0.0f)
                delta = fminf(delta, fmaxf(0.0f, YAW_LEAD_LIMIT - offset));
            else
                delta = fmaxf(delta, fminf(0.0f, -YAW_LEAD_LIMIT - offset));
            pos->set = s->target = wrap(s->target + delta);
            s->lead = wrap(s->target - pos->fdb);
            err = clip(s->lead, YAW_LEAD_LIMIT);
        }
        else
        {
            s->lead = err = clip(wrap(s->target - pos->fdb + s->stick * dt), YAW_LEAD_LIMIT);
            pos->set = s->target = wrap(pos->fdb + err);
        }
        err = dead(err, YAW_ANGLE_DEAD);
        s->rate_set = clip(step_pid(pos, err, dt, fabsf(err) <= YAW_POS_I_ZONE)
                           + YAW_RC_FF * s->stick, YAW_RATE_LIMIT);
#if YAW_GYRO_SIGN != 0
        rate->fdb = s->feedback = YAW_GYRO_SIGN * in->gyro_z;
        rate->set = s->rate_set;
        step_pid(rate, rate->set - rate->fdb, dt, 1);
#endif
    }

    if (in->spinning)
    {
        /* 直接保持世界系朝向，不通过编码器与 IMU 角度差估算底盘转动。
         * 控制量按 IMU 新帧更新。 */
        rate->set = s->rate_set;
        rate->fdb = s->feedback = YAW_SPIN_GYRO_SIGN * in->gyro_z;
        err = dead(rate->set - rate->fdb, YAW_SPIN_RATE_DEAD);
        s->release_active = (stick_rate == 0.0f &&
                             YAW_SPIN_BASE_SIGN * rate->fdb > YAW_SPIN_RATE_DEAD);
        s->release_damp = s->release_active
                        ? -YAW_SPIN_RELEASE_DAMP * rate->fdb : 0.0f;
        if (new_imu_frame)
        {
            rate->error[1] = rate->error[0];
            rate->error[0] = err;
            rate->Pout = YAW_SPIN_RATE_KP * err;
            rate->Iout = 0.0f;
            /* 波形显示云台沿底盘自转方向运动时过冲更大。
             * 该方向使用 gyro 反馈增加与角速度成比例的制动，不依赖摇杆符号。 */
            rate->Dout = YAW_SPIN_BASE_SIGN * rate->fdb > YAW_SPIN_RATE_DEAD
                       ? -YAW_SPIN_SAME_DIR_DAMP * rate->fdb : 0.0f;
            rate->Dout += s->release_damp;
            rate->out = clip(rate->Pout + rate->Dout, YAW_OUT_LIMIT);
        }
        relative = 0.0f;
    }
    else
    {
        s->release_active = 0;
        s->release_damp = 0.0f;
#if YAW_GYRO_SIGN == 0
        rate->set = s->rate_set;
        rate->fdb = s->feedback = motor_rate;
        err = rate->set - rate->fdb;
        step_pid(rate, err, tick, 1);
        if (fabsf(err) <= YAW_MOTOR_RATE_DEAD) rate->out = 0;
#else
        relative = 0.0f;
        (void)tick;
        (void)motor_rate;
#endif
    }
    s->friction = 0;
    if (YAW_FRIC_RAMP > 0.0f)
        s->friction = YAW_FRIC_CMD * clip((s->stick - (in->spinning ? s->feedback : relative)) /
                                           fmaxf(YAW_FRIC_RAMP, 0.0001f), 1.0f);
    raw = clip(rate->out + s->friction, YAW_OUT_LIMIT);
    s->output = clip(filter(&s->lowpass, filter(&s->notch, raw)), YAW_OUT_LIMIT);
}
