#ifndef YAW_CONTROL_H
#define YAW_CONTROL_H
#include "pid.h"
#include "yaw_config.h"

typedef struct {
    uint32_t frame, ms;
    float yaw, gyro_z;
    uint8_t valid;
    uint8_t spinning;
} yaw_sample_t;

typedef struct {
    float b0, b1, b2, a1, a2, z1, z2;
} yaw_filter_t;

typedef struct {
    uint32_t frame, ms, updates, missed, period_ms;
    uint8_t active;
    float target, lead, stick, base, rate_set, feedback, friction, output;
    float release_damp;
    uint8_t release_active;
    yaw_filter_t notch, lowpass;
} yaw_state_t;

void yaw_reset(yaw_state_t *s, pid_type_def *pos, pid_type_def *rate);
void yaw_step(yaw_state_t *s, pid_type_def *pos, pid_type_def *rate,
              const yaw_sample_t *in, uint32_t now, float stick_rate,
              float motor_rate);
float yaw_stick_rate(float channel, float max_rate);
#endif
