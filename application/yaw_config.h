#ifndef YAW_CONFIG_H
#define YAW_CONFIG_H

/* Single-board sentry. All angles in rad, rates in rad/s, times in s.
 * PID gains below retain the project's discrete 3 ms convention. */
#define YAW_TASK_MS             3U
#define YAW_IMU_TIMEOUT_MS     50U
#define YAW_POS_KP             20.0f
#define YAW_POS_KI              0.0f
#define YAW_POS_KD              0.0f
#define YAW_POS_I_LIMIT         0.0f
#define YAW_POS_I_ZONE          0.08f
#define YAW_RATE_LIMIT        200.0f
#define YAW_OUT_LIMIT       17000.0f
#define YAW_RC_DEAD             5.0f
#define YAW_RC_EXPO             0.6f
#define YAW_RC_TAU              0.015f
#define YAW_RC_FF               1.0f
#define YAW_LEAD_LIMIT          0.20f
#define YAW_ANGLE_DEAD          0.003f

/* Keep motor rate feedback until HIPNUC axis/sign and gains are measured.
 * Set sign to +1 or -1 AND supply a positive gyro Kp to opt in. */
#define YAW_GYRO_SIGN           0
#if YAW_GYRO_SIGN != 0 && YAW_GYRO_SIGN != 1 && YAW_GYRO_SIGN != -1
#error Invalid YAW_GYRO_SIGN
#endif
#define YAW_GYRO_KP             0.0f
#define YAW_GYRO_KI             0.0f
#define YAW_GYRO_KD             0.0f
#define YAW_RATE_I_LIMIT        0.0f
#define YAW_MOTOR_KP         4500.0f
#define YAW_MOTOR_KI            0.0f
#define YAW_MOTOR_KD           20.0f
#define YAW_MOTOR_RATE_DEAD     1.3f

/* Direct-drive GM6020, gimbal HIPNUC only. Provisional clockwise
 * revolution in 1 s at command +4, assuming CCW-positive coordinates.
 * Keep the estimate disconnected until speed and feedback sign are verified. */
#define YAW_SPIN_ESTIMATE       (-6.283185307f / 4.0f)
#define YAW_SPIN_SCALE          0.0f  /* replace with measured signed scale */
#define YAW_SPIN_TAU            0.05f
#define YAW_SPIN_DEAD           0.05f
#define YAW_FRIC_CMD            0.0f
#define YAW_FRIC_RAMP           0.0f
/* TODO measure resonance first. Zero Hz bypasses each output filter.
 * Filter clock is the CAN task, including when the gyro PID is held. */
#define YAW_NOTCH_HZ            0.0f
#define YAW_NOTCH_Q             1.5f
#define YAW_LOWPASS_HZ          0.0f
#endif
