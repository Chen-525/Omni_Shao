#ifndef YAW_CONFIG_H
#define YAW_CONFIG_H

/* 单板哨兵参数。角度单位为 rad，角速度单位为 rad/s，时间单位为 s。
 * PID 系数沿用工程原有的 3 ms 离散周期约定。 */
#define YAW_TASK_MS             3U
#define YAW_IMU_TIMEOUT_MS     50U
#define GIMBAL_YAW_MOTOR_IMU_ANGLE_PID_KP        27.0f
#define GIMBAL_YAW_MOTOR_IMU_ANGLE_PID_KI         0.0f
#define GIMBAL_YAW_MOTOR_IMU_ANGLE_PID_KD         0.0f
#define GIMBAL_YAW_MOTOR_IMU_ANGLE_PID_MAX_OUT  200.0f
#define GIMBAL_YAW_MOTOR_IMU_ANGLE_PID_MAX_IOUT   0.0f
#define YAW_POS_I_ZONE          0.08f
#define GIMBAL_YAW_MOTOR_IMU_SPEED_PID_KP      3500.0f
#define GIMBAL_YAW_MOTOR_IMU_SPEED_PID_KI         0.0f
#define GIMBAL_YAW_MOTOR_IMU_SPEED_PID_KD        20.0f
#define GIMBAL_YAW_MOTOR_IMU_SPEED_PID_MAX_OUT 17000.0f
#define GIMBAL_YAW_MOTOR_IMU_SPEED_PID_MAX_IOUT   0.0f
#define YAW_RATE_LIMIT GIMBAL_YAW_MOTOR_IMU_ANGLE_PID_MAX_OUT
#define YAW_OUT_LIMIT GIMBAL_YAW_MOTOR_IMU_SPEED_PID_MAX_OUT
#define YAW_RC_DEAD             5.0f
#define YAW_RC_EXPO             0.6f
#define YAW_RC_TAU              0.015f
#define YAW_RC_FF               1.0f
#define YAW_LEAD_LIMIT          0.20f
#define YAW_ANGLE_DEAD          0.003f

/* HIPNUC 轴向、符号和增益确认前，普通模式继续使用电机角速度反馈。
 * 只有在此处设为 +1 或 -1，并填写正的陀螺仪 Kp，才会切换到陀螺仪反馈。 */
#define YAW_GYRO_SIGN           1
#if YAW_GYRO_SIGN != 0 && YAW_GYRO_SIGN != 1 && YAW_GYRO_SIGN != -1
#error YAW_GYRO_SIGN 只能设为 -1、0 或 1
#endif
#define YAW_GYRO_KP             19000.0f
#define YAW_GYRO_KI             0.0f
#define YAW_GYRO_KD             0.0f
#define YAW_RATE_I_LIMIT        0.0f
#define YAW_MOTOR_RATE_DEAD     0.5f

/* 小陀螺模式以内环 HIPNUC 世界系 gyro Z 角速度闭环。
 * 轴向应与解算出的世界系 Yaw 一致，参数与跟随模式分开配置。 */
#define YAW_SPIN_GYRO_SIGN      1
#define YAW_SPIN_RATE_KP        13500.0f
#define YAW_SPIN_RATE_DEAD      0.05f

/* 云台世界系 Yaw 沿底盘自转方向运动时增加的常规速度阻尼。
 * 方向由 CHASSIS_SPIN_RATE 的正负决定。 */
#define YAW_SPIN_BASE_SIGN      1
#define YAW_SPIN_SAME_DIR_DAMP  1800.0f

/* 小陀螺拨杆回中后，若云台仍沿底盘方向运动，则额外增加制动。
 * 可根据 VOFA 松杆波形调整。 */
#define YAW_SPIN_RELEASE_DAMP   1800.0f
#define YAW_FRIC_CMD            0.0f
#define YAW_FRIC_RAMP           0.0f

/* 共振频率实测后再设置。设为 0 Hz 时旁路对应输出滤波器。
 * 滤波器周期按 CAN 控制任务计算，即使陀螺仪 PID 保持输出也不变。 */
#define YAW_NOTCH_HZ            0.0f
#define YAW_NOTCH_Q             1.5f
#define YAW_LOWPASS_HZ          0.0f
#endif
