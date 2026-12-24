#include "shoot_task.h"
#include "can_receive.h"
#include "cmsis_os.h"
#include "math.h"
#include "remote_control.h"
#include "gimbal_task.h"


typedef enum
{
    SHOOT_OFF = 0,  
    SHOOT_READ,  
    SHOOT_FIRING 
} shoot_state_e;

static const volatile RC_ctrl_t *shoot_rc = NULL;
static const motor_measure_t *trigger_measure = NULL; 
static const motor_measure_t *fric_l_measure  = NULL; 
static const motor_measure_t *fric_r_measure  = NULL;

static pid_type_def trigger_speed_pid;
static pid_type_def fric_speed_pid[2];

static shoot_state_e shoot_state = SHOOT_OFF;
static int8_t sw_last = 0; 

static uint8_t vision_auto_fire_latched;
//拨弹盘位置
static int16_t  trigger_last_ecd = 0;
static fp32     trigger_cont_ecd = 0.0f;     //ecd 计数
static fp32     trigger_target_ecd = 0.0f;   //目标连续角度
static uint32_t trigger_step_tick = 0;
static uint8_t  trigger_step_started = 0;
static uint8_t  trigger_fault = 0;

//通道五位置
static int8_t shoot_switch_pos(void)
{
    int16_t v;

    if (shoot_rc == NULL) return 0;
    v = shoot_rc->rc.ch[SHOOT_SWITCH_CH];
    if (v > SHOOT_SW_UP_TH)   return  1;
    if (v < SHOOT_SW_DOWN_TH) return -1;
    return 0;
}

static void shoot_set_control(void)
{
    int8_t sw;

    shoot_rc = get_remote_control_point();
    if (shoot_rc == NULL) return;
    
    if (shoot_rc->rc.s[1] == 3)
    {
        shoot_state = SHOOT_OFF;
        sw_last = 0;
        return;
    }

    sw = shoot_switch_pos();
    if (sw != sw_last)
    {
        if (sw == 1)   
        {
            if (shoot_state == SHOOT_OFF)
                shoot_state = SHOOT_READ;    //启动摩擦轮
            else
                shoot_state = SHOOT_OFF;     //停止
        }
        else if ((sw == -1) && shoot_state == SHOOT_READ)      
        {
            shoot_state = SHOOT_FIRING;      //拨弹
        }
        sw_last = sw;
    }
}

//static uint8_t shoot_fric_ready(void)
//{
//    fp32 l = (fp32)fric_l_measure->speed_rpm * FRIC_DIR_L;
//    fp32 r = (fp32)fric_r_measure->speed_rpm * FRIC_DIR_R;
//    fp32 th = FRIC_TARGET_RPM * FRIC_JUDGE_WAIT;

//    return (l > th && r > th) ? 1 : 0;

//ecd 计数
static void trigger_angle_update(void)
{
    int32_t d;
    int32_t now = (int32_t)trigger_measure->ecd;

    d = now - (int32_t)trigger_last_ecd;
    if (d > 4096)       d -= 8192;
    else if (d < -4096) d += 8192;

    trigger_cont_ecd += (fp32)d * TRIGGER_POS_DIR;
    trigger_last_ecd = (int16_t)now;
}

//刹车
static int16_t fric_brake_current(const motor_measure_t *m)
{
    fp32 v = (fp32)m->speed_rpm;
    fp32 i;

    if (v > -FRIC_BRAKE_STOP_RPM && v < FRIC_BRAKE_STOP_RPM)
        return 0;

    i = -FRIC_BRAKE_KP * v;
    if (i > FRIC_BRAKE_MAX_OUT)        i = FRIC_BRAKE_MAX_OUT;
    else if (i < -FRIC_BRAKE_MAX_OUT)  i = -FRIC_BRAKE_MAX_OUT;
    return (int16_t)i;
}


//控制环
static void shoot_control_loop(void)
{
    int16_t trigger_current = 0;
    int16_t fric_l_current = 0;
    int16_t fric_r_current = 0;
        fp32 err_ecd;
        fp32 rpm_ref;

    trigger_angle_update();   //每 1ms 更新多圈角度

    if (shoot_state == SHOOT_OFF)
    {
        PID_clear(&trigger_speed_pid);
        PID_clear(&fric_speed_pid[0]);
        PID_clear(&fric_speed_pid[1]);
        trigger_target_ecd = trigger_cont_ecd;
        trigger_step_started = 0;
        trigger_fault = 0;
//刹车
        CAN_cmd_shoot(0,
                      fric_brake_current(fric_l_measure),
                      0,
                      fric_brake_current(fric_r_measure));
        return;
    }

//摩擦轮
    fric_l_current = (int16_t)PID_calc(&fric_speed_pid[0], (fp32)fric_l_measure->speed_rpm,
                                       FRIC_TARGET_RPM * FRIC_DIR_L);
    fric_r_current = (int16_t)PID_calc(&fric_speed_pid[1], (fp32)fric_r_measure->speed_rpm,
                                       FRIC_TARGET_RPM * FRIC_DIR_R);

//拨弹盘
    if (shoot_state == SHOOT_FIRING)
    {
        uint32_t now_tick = HAL_GetTick();
        fp32 trigger_speed_now;

        if (trigger_step_started == 0)
        {
            trigger_step_started = 1;
            trigger_step_tick = now_tick;
            trigger_target_ecd += TRIGGER_ECD_PER_BULLET;
        }
        else if ((uint32_t)(now_tick - trigger_step_tick) >= (uint32_t)TRIGGER_STEP_MS)
        {
            trigger_step_tick += (uint32_t)TRIGGER_STEP_MS;
            trigger_target_ecd += TRIGGER_ECD_PER_BULLET;
        }

        err_ecd = trigger_target_ecd - trigger_cont_ecd;

        // 只有误差很大且电机几乎不转，才判卡死
        trigger_speed_now = (fp32)trigger_measure->speed_rpm * TRIGGER_POS_DIR;
        if ((err_ecd > TRIGGER_FAULT_ECD || err_ecd < -TRIGGER_FAULT_ECD) &&
            fabsf(trigger_speed_now) < TRIGGER_FAULT_RPM)
        {
            trigger_fault = 1;
            trigger_target_ecd = trigger_cont_ecd;
        }

        if (trigger_fault)
        {
            PID_clear(&trigger_speed_pid);
            trigger_current = 0;
        }
        else
        {
            //角度环
            rpm_ref = err_ecd * TRIGGER_POS_KP;
            if (rpm_ref > TRIGGER_MAX_RPM)        rpm_ref = TRIGGER_MAX_RPM;
            else if (rpm_ref < -TRIGGER_MAX_RPM)  rpm_ref = -TRIGGER_MAX_RPM;

            //速度环
            trigger_current = (int16_t)PID_calc(&trigger_speed_pid,
                                                (fp32)trigger_measure->speed_rpm * TRIGGER_POS_DIR,
                                                rpm_ref);
        }
    }
    else
    {
        PID_clear(&trigger_speed_pid);
        trigger_target_ecd = trigger_cont_ecd;
        trigger_step_started = 0;
        trigger_fault = 0;
        trigger_current = 0;
    }

    CAN_cmd_shoot(trigger_current, fric_l_current, 0, fric_r_current);   /* 0x201 拨弹 / 0x202 左 / 0x204 右 */
}

static void shoot_init(void)
{
    const fp32 t[3] = {TRIGGER_SPEED_KP, TRIGGER_SPEED_KI, TRIGGER_SPEED_KD};
    const fp32 f[3] = {FRIC_SPEED_KP, FRIC_SPEED_KI, FRIC_SPEED_KD};

    shoot_rc       = get_remote_control_point();
    trigger_measure = get_shoot_motor_measure_point(0);   // 0x201 拨弹 2006
    fric_l_measure  = get_shoot_motor_measure_point(1);   // 0x202 左摩擦轮
    fric_r_measure  = get_shoot_motor_measure_point(3);   // 右摩擦轮反馈实际在 0x203 -> motor_gimbal[5]

    PID_init(&trigger_speed_pid,  PID_POSITION, t, TRIGGER_MAX_OUT, TRIGGER_MAX_IOUT);
    PID_init(&fric_speed_pid[0],  PID_POSITION, f, FRIC_MAX_OUT, FRIC_MAX_IOUT);
    PID_init(&fric_speed_pid[1],  PID_POSITION, f, FRIC_MAX_OUT, FRIC_MAX_IOUT);

    trigger_last_ecd = (int16_t)trigger_measure->ecd;
    trigger_cont_ecd = 0.0f;
    trigger_target_ecd = 0.0f;
    trigger_step_started = 0;
    trigger_fault = 0;
    shoot_state = SHOOT_OFF;
    sw_last = 0;
}
//自瞄开火
void shoot_vision_auto_fire_set(uint8_t enable)
{
    if (enable && shoot_state == SHOOT_READ)
    {
        shoot_state = SHOOT_FIRING;
        vision_auto_fire_latched = 1U;
    }
    else if (!enable && vision_auto_fire_latched)
    {
        vision_auto_fire_latched = 0U;
        if (shoot_state == SHOOT_FIRING)
            shoot_state = SHOOT_READ;
    }
}

void shoot_task(void const *argument)
{
    (void)argument;
    shoot_init();

    while (1)
    {
        if(!remote_control_allow())
        {
            shoot_state = SHOOT_OFF;
            sw_last = 0;
            shoot_control_loop();
        }
        else
        {
            shoot_set_control();
            shoot_vision_auto_fire_set(
    get_yaw_motor_point()->aimbot_mode != 0U &&
    vision_cmd_is_fresh() &&
    get_vision_cmd_point()->shoot != 0U);
            shoot_control_loop();
        }
        
        vTaskDelay(1);
    }
}
