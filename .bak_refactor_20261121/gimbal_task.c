#include "chassis_task.h"
#include "can_receive.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "math.h"
#include "arm_math.h"
#include "gimbal_task.h"
#include "INS_task.h"

gimbal_motor_t gimbal_motor; 
gimbal_motor_t gimbal_motor_pitch; 

volatile fp32 gimbal_rel_angle_deg = 0.0f;
static uint16_t yaw_last_ecd = 0;
static fp32 yaw_cont_angle = 0.0f;

#define FOLLOW_INS_SIGN       1.0f
#define FOLLOW_ADJUST_SPEED   200.0f
#define FOLLOW_ADJUST_SIGN   (-1.0f)
#define FOLLOW_RC_DEADBAND    60
// 角度环(INS) -> 目标转速 -> 速度环 -> 电流
#define FOLLOW_YAW_ANGLE_KP       600.0f
#define FOLLOW_YAW_ANGLE_KI       0.0f
#define FOLLOW_YAW_ANGLE_KD       0.0f
#define FOLLOW_YAW_ANGLE_MAX_OUT  10000.0f
#define FOLLOW_YAW_ANGLE_MAX_IOUT 0.0f
// 速度环
#define FOLLOW_YAW_SPEED_KP       100.0f
#define FOLLOW_YAW_SPEED_KI       0.0f
#define FOLLOW_YAW_SPEED_KD       0.0f
#define FOLLOW_YAW_SPEED_MAX_OUT  30000.0f
#define FOLLOW_YAW_SPEED_MAX_IOUT 0.0f
// 前馈:角度误差30,限幅500
#define FOLLOW_FF_GAIN            30.0f
#define FOLLOW_FF_MAX             500.0f
// 输出方向
#define FOLLOW_OUT_SIGN           1.0f


static uint8_t follow_hold_flag = 0;
static uint8_t follow_entry_align = 0;   /* 进入 (1,2) 时先用相对角环对正车头 */
static fp32 follow_lock_rad = 0.0f;     // 锁定的世界朝向
static fp32 ins_yaw_cont = 0.0f;        // INS 连续角度
static fp32 ins_yaw_last = 0.0f;
static pid_type_def follow_yaw_angle_pid;   // 角度环
static pid_type_def follow_yaw_speed_pid;   // 速度环

// yaw
#define YAW_ANGLE_KP       1.5f
#define YAW_ANGLE_KI       0.0f
#define YAW_ANGLE_KD       0.0f
#define YAW_ANGLE_MAX_RPM  180.0f  

#define YAW_SPEED_KP       200.0f
#define YAW_SPEED_KI       0.1f
#define YAW_SPEED_KD       0.0f
#define YAW_SPEED_MAX_OUT  30000.0f 
#define YAW_SPEED_MAX_IOUT 100.0f

#define YAW_BELT_RATIO       1.0f   
#define YAW_MAX_BARREL_ANGLE 180.0f 

// pitch
#define PITCH_ECD_MIN        1450.0f
#define PITCH_ECD_MAX        2600.0f

#define PITCH_ANGLE_KP       5.0f
#define PITCH_ANGLE_KI       0.0f
#define PITCH_ANGLE_KD       0.2f
#define PITCH_ANGLE_MAX_RPM  200.0f 

#define PITCH_SPEED_KP       100.0f
#define PITCH_SPEED_KI       1.0f
#define PITCH_SPEED_KD       0.0f
#define PITCH_SPEED_MAX_OUT  30000.0f
#define PITCH_SPEED_MAX_IOUT 3000.0f

#define PITCH_RC_DIR    (-1.0f)

static void gimbal_mode_switch(gimbal_motor_t *m)
{
    if (m->chassis_RC == NULL)
    {
        m->chassis_RC = get_remote_control_point();
        m->gimbal_mode = CHASSIS_NO_MOVE;
        return;
    }
    if (m->chassis_RC->rc.s[1] == 3)
        m->gimbal_mode = CHASSIS_NO_MOVE;
    else if (m->chassis_RC->rc.s[1] == 2 ||
            (m->chassis_RC->rc.s[0] == 2 && m->chassis_RC->rc.s[1] == 1) ||
            (m->chassis_RC->rc.s[0] == 3 && m->chassis_RC->rc.s[1] == 1 ))
        m->gimbal_mode = CHASSIS_MOVE_NORMAL;
    else
        m->gimbal_mode = CHASSIS_NO_MOVE;
}


static fp32 gimbal_motor_get_angle(const gimbal_motor_t *m)
{
    fp32 angle = (fp32)m->gimbal_motor_measure->ecd * 360.0f / 8192.0f - m->zero_angle;
    if (angle > 180.0f)        angle -= 360.0f;
    else if (angle < -180.0f)  angle += 360.0f;
    return angle;
}

//外环
static fp32 gimbal_angle_loop(gimbal_motor_t *m, fp32 set_angle)
{
    fp32 ref_angle = gimbal_motor_get_angle(m);
    fp32 error_angle = set_angle - ref_angle;
    m->ref_angle = ref_angle;
    m->set_angle = set_angle;

    if (error_angle > 180.0f)
        return PID_calc(&m->gimbal_pid, ref_angle + 180.0f, set_angle - 180.0f);
    else if (error_angle < -180.0f)
        return PID_calc(&m->gimbal_pid, ref_angle - 180.0f, set_angle + 180.0f);
    else
        return PID_calc(&m->gimbal_pid, ref_angle, set_angle);
}

//内环
static fp32 gimbal_speed_loop(gimbal_motor_t *m, fp32 target_rpm)
{
    fp32 speed_rpm = (fp32)m->gimbal_motor_measure->speed_rpm;
    return PID_calc(&m->gimbal_speed_pid, speed_rpm, target_rpm);
}



static void ins_yaw_update_continuous(void)
{
    const fp32 RAD2DEG = 57.2957795f;
    fp32 yaw = get_INS_angle_point()[INS_YAW_ADDRESS_OFFSET] * RAD2DEG * FOLLOW_INS_SIGN;

    fp32 delta = yaw - ins_yaw_last;
    if (delta > 180.0f)        delta -= 360.0f;
    else if (delta < -180.0f)  delta += 360.0f;
    ins_yaw_cont += delta;
    ins_yaw_last = yaw;
}


// 跟随模式
static void gimbal_yaw_follow(gimbal_motor_t *m)
{
    ins_yaw_update_continuous();
    const fp32 DEG2RAD = 0.0174532925f;
    fp32 ins_rad = ins_yaw_cont * DEG2RAD;          //连续角度 -> 弧度

    if (follow_hold_flag == 0)
    {
        /* 进入 (1,2) 底盘跟随云台：先把炮台转到当前车头方向 */
        if (m->chassis_RC->rc.s[0] == 1 && m->chassis_RC->rc.s[1] == 2)
            follow_lock_rad = ins_rad - gimbal_rel_angle_deg * DEG2RAD;
        else
            follow_lock_rad = ins_rad;              // 其他挡位锁当前炮台朝向
        PID_clear(&follow_yaw_angle_pid);
        PID_clear(&follow_yaw_speed_pid);
        follow_hold_flag = 1;
    }

    fp32 ch_adj = (fp32)m->chassis_RC->rc.ch[0];
    if (FOLLOW_ADJUST_SPEED > 0.0f &&
        m->chassis_RC->rc.s[1] == 2 &&
        (m->chassis_RC->rc.s[0] == 1 || m->chassis_RC->rc.s[0] == 2) &&
        (ch_adj > FOLLOW_RC_DEADBAND || ch_adj < -FOLLOW_RC_DEADBAND))
        follow_lock_rad += FOLLOW_ADJUST_SIGN * (ch_adj / 660.0f) * FOLLOW_ADJUST_SPEED * DEG2RAD * 0.001f;

    // 角度环:INS 误差 -> 目标电机转速(rpm)
    fp32 speed_set = PID_calc(&follow_yaw_angle_pid, ins_rad, follow_lock_rad);

    // 前馈:误差 x 30,限幅500
    fp32 feedforward = (follow_lock_rad - ins_rad) * FOLLOW_FF_GAIN;
    if (feedforward > FOLLOW_FF_MAX)        feedforward = FOLLOW_FF_MAX;
    else if (feedforward < -FOLLOW_FF_MAX)  feedforward = -FOLLOW_FF_MAX;
    speed_set += feedforward;

    if (speed_set > FOLLOW_YAW_ANGLE_MAX_OUT)        speed_set = FOLLOW_YAW_ANGLE_MAX_OUT;
    else if (speed_set < -FOLLOW_YAW_ANGLE_MAX_OUT)  speed_set = -FOLLOW_YAW_ANGLE_MAX_OUT;

    // 速度环
    fp32 speed_now = (fp32)m->gimbal_motor_measure->speed_rpm;
    fp32 yaw_current = PID_calc(&follow_yaw_speed_pid, speed_now, speed_set);

    m->ref_angle = ins_rad;
    m->set_angle = follow_lock_rad;     
    m->given_current = (int16_t)(FOLLOW_OUT_SIGN * yaw_current);
}
void gimbal_yaw_mode(gimbal_motor_t *m)
{
    gimbal_mode_switch(m);

    // 拨杆挡位一变，下一次进入跟随时重新锁存 
    {
        static int8_t last_s0 = -1, last_s1 = -1;
        int8_t s0 = m->chassis_RC->rc.s[0];
        int8_t s1 = m->chassis_RC->rc.s[1];
        if (s0 != last_s0 || s1 != last_s1)
        {
            last_s0 = s0;
            last_s1 = s1;
            follow_hold_flag = 0;
            if (s0 == 1 && s1 == 2)
                follow_entry_align = 1;
        }
    }

    int32_t delta = (int32_t)m->gimbal_motor_measure->ecd - (int32_t)yaw_last_ecd;
    if (delta > 4096)        delta -= 8192;
    else if (delta < -4096)  delta += 8192;
    yaw_cont_angle += (fp32)delta * 360.0f / 8192.0f;
    yaw_last_ecd = m->gimbal_motor_measure->ecd;
    gimbal_rel_angle_deg = yaw_cont_angle / YAW_BELT_RATIO;   // 炮台相对底盘角度
    while (gimbal_rel_angle_deg > 180.0f)  gimbal_rel_angle_deg -= 360.0f;
    while (gimbal_rel_angle_deg < -180.0f) gimbal_rel_angle_deg += 360.0f;

    /* 进入 (1,2)：先把炮台用相对角环拉回车头，到位后再世界锁定 */
    if (follow_entry_align)
    {
        /* 中途切走就取消入口对齐，不要影响其他挡位 */
        if (!(m->chassis_RC->rc.s[0] == 1 && m->chassis_RC->rc.s[1] == 2))
        {
            follow_entry_align = 0;
        }
        else if (gimbal_rel_angle_deg > -2.0f && gimbal_rel_angle_deg < 2.0f)
        {
            follow_entry_align = 0;
        }
        else
        {
            fp32 target_rpm = gimbal_angle_loop(m, 0.0f);
            m->given_current = (int16_t)gimbal_speed_loop(m, target_rpm);
            return;
        }
    }

    if (m->chassis_RC->rc.s[1] == 2)
    {
        gimbal_yaw_follow(m);
        return;
    }

    if (follow_hold_flag != 0)
    {
        follow_hold_flag = 0;
        PID_clear(&m->gimbal_pid);
        PID_clear(&m->gimbal_speed_pid);
    }

    if (m->gimbal_mode == CHASSIS_NO_MOVE)
    {
        /* 急停只断输出，不清连续相对角 */
        PID_clear(&m->gimbal_pid);
        PID_clear(&m->gimbal_speed_pid);
        m->given_current = 0;
        return;
    }

    fp32 barrel_set = m->chassis_RC->rc.ch[0] * YAW_MAX_BARREL_ANGLE / 660.0f;
    if (barrel_set > YAW_MAX_BARREL_ANGLE)        barrel_set = YAW_MAX_BARREL_ANGLE;
    else if (barrel_set < -YAW_MAX_BARREL_ANGLE)  barrel_set = -YAW_MAX_BARREL_ANGLE;
    m->set_angle = barrel_set * YAW_BELT_RATIO;

    fp32 target_rpm = gimbal_angle_loop(m, m->set_angle);
    m->given_current = (int16_t)gimbal_speed_loop(m, target_rpm);
}

void gimbal_pitch_mode(gimbal_motor_t *m)
{
    gimbal_mode_switch(m);
    if (m->gimbal_mode == CHASSIS_NO_MOVE)
    {
        PID_clear(&m->gimbal_pid);
        PID_clear(&m->gimbal_speed_pid);
        m->given_current = 0;
        return;
    }

    // 摇杆直接映射到整段机械行程(绝对 ecd)
    fp32 set_ecd = PITCH_ECD_MIN
             + (PITCH_RC_DIR * (fp32)m->chassis_RC->rc.ch[1] + 660.0f)
               * (PITCH_ECD_MAX - PITCH_ECD_MIN) / 1320.0f;
    fp32 set_angle = set_ecd * 360.0f / 8192.0f - m->zero_angle;   // 转成相对零位的角度
    m->set_angle = set_angle;
    fp32 target_rpm = gimbal_angle_loop(m, m->set_angle);
    m->given_current = (int16_t)gimbal_speed_loop(m, target_rpm);
}

void gimbal_motor_init(gimbal_motor_t *m, uint8_t measure_index,
                       fp32 akp, fp32 aki, fp32 akd, fp32 angle_max_rpm,
                       fp32 skp, fp32 ski, fp32 skd, fp32 speed_max_out, fp32 speed_max_iout)
{
    m->chassis_RC = get_remote_control_point();
    m->gimbal_motor_measure = get_gimbal_motor_measure_point(measure_index);


    uint32_t feedback_wait_ms = 500;
    while (m->gimbal_motor_measure->ecd == 0 && feedback_wait_ms > 0)
    {
        osDelay(1);
        feedback_wait_ms--;
    }
    m->zero_angle = (fp32)m->gimbal_motor_measure->ecd * 360.0f / 8192.0f;

    const fp32 a[3] = {akp, aki, akd};   // 角度环参数 
    const fp32 s[3] = {skp, ski, skd};   // 速度环参数 
    PID_init(&m->gimbal_pid,       PID_POSITION, a, angle_max_rpm, 0.0f);
    PID_init(&m->gimbal_speed_pid, PID_POSITION, s, speed_max_out, speed_max_iout);
}

void gimbal_task(void const * argument)
{
    gimbal_motor_init(&gimbal_motor, 0,
                      YAW_ANGLE_KP, YAW_ANGLE_KI, YAW_ANGLE_KD, YAW_ANGLE_MAX_RPM,
                      YAW_SPEED_KP, YAW_SPEED_KI, YAW_SPEED_KD, YAW_SPEED_MAX_OUT, YAW_SPEED_MAX_IOUT);
    gimbal_motor_init(&gimbal_motor_pitch, 1,
                      PITCH_ANGLE_KP, PITCH_ANGLE_KI, PITCH_ANGLE_KD, PITCH_ANGLE_MAX_RPM,
                      PITCH_SPEED_KP, PITCH_SPEED_KI, PITCH_SPEED_KD, PITCH_SPEED_MAX_OUT, PITCH_SPEED_MAX_IOUT);

    ins_yaw_last = get_INS_angle_point()[INS_YAW_ADDRESS_OFFSET] * 57.2957795f * FOLLOW_INS_SIGN;
    ins_yaw_cont = 0.0f;
    const fp32 apid[3] = {FOLLOW_YAW_ANGLE_KP, FOLLOW_YAW_ANGLE_KI, FOLLOW_YAW_ANGLE_KD};
    PID_init(&follow_yaw_angle_pid, PID_DELTA, apid, FOLLOW_YAW_ANGLE_MAX_OUT, FOLLOW_YAW_ANGLE_MAX_IOUT);
    const fp32 spid[3] = {FOLLOW_YAW_SPEED_KP, FOLLOW_YAW_SPEED_KI, FOLLOW_YAW_SPEED_KD};
    PID_init(&follow_yaw_speed_pid, PID_DELTA, spid, FOLLOW_YAW_SPEED_MAX_OUT, FOLLOW_YAW_SPEED_MAX_IOUT);
    yaw_last_ecd = gimbal_motor.gimbal_motor_measure->ecd;
    yaw_cont_angle = 0.0f;
    while (1)
    {
        gimbal_yaw_mode(&gimbal_motor);
        gimbal_pitch_mode(&gimbal_motor_pitch);
        CAN_cmd_gimbal_motor(gimbal_motor.given_current, 0, 0, 0);   /* CAN1 0x1FF 只剩 yaw */
        CAN_cmd_pitch_can2(gimbal_motor_pitch.given_current);        /* CAN2 0x205 pitch */
        vTaskDelay(1);
    }
}
