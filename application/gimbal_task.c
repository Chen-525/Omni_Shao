#include "chassis_task.h"
#include "can_receive.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "math.h"
#include "gimbal_task.h"
#include "INS_task.h"

/* ---------------- yaw 正常运动参数 ---------------- */

#define GIMBAL_YAW_ANGLE_KP          100.0f
#define GIMBAL_YAW_ANGLE_KI          0.0f
#define GIMBAL_YAW_ANGLE_KD          10.0f
#define GIMBAL_YAW_ANGLE_MAX_OUT     15000.0f
#define GIMBAL_YAW_ANGLE_MAX_IOUT    0.0f
                                     
#define GIMBAL_YAW_SPEED_KP          1000.0f
#define GIMBAL_YAW_SPEED_KI          0.0f
#define GIMBAL_YAW_SPEED_KD          0.0f
#define GIMBAL_YAW_SPEED_MAX_OUT     30000.0f
#define GIMBAL_YAW_SPEED_MAX_IOUT    100.0f

/* ---------------- yaw 底盘跟随锁定参数 ---------------- */

#define WORLD_FOLLOW_ANGLE_KP        110.22f//尝试让底盘跟快点，再改KP
#define WORLD_FOLLOW_ANGLE_KI        0.0f
#define WORLD_FOLLOW_ANGLE_KD        10.0f
#define WORLD_FOLLOW_ANGLE_MAX_OUT   15000.0f
#define WORLD_FOLLOW_ANGLE_MAX_IOUT  0.0f
                                     
#define WORLD_FOLLOW_SPEED_KP        1000.0f
#define WORLD_FOLLOW_SPEED_KI        0.0f
#define WORLD_FOLLOW_SPEED_KD        0.0f
#define WORLD_FOLLOW_SPEED_MAX_OUT   30000.0f
#define WORLD_FOLLOW_SPEED_MAX_IOUT  100.0f

/* ---------------- yaw 小陀螺锁定参数 ---------------- */

#define WORLD_SPIN_ANGLE_KP        95.0f
#define WORLD_SPIN_ANGLE_KI        0.0f
#define WORLD_SPIN_ANGLE_KD        10.0f
#define WORLD_SPIN_ANGLE_MAX_OUT   15000.0f
#define WORLD_SPIN_ANGLE_MAX_IOUT  0.0f
                                   
#define WORLD_SPIN_SPEED_KP        1000.0f
#define WORLD_SPIN_SPEED_KI        0.0f
#define WORLD_SPIN_SPEED_KD        0.0f
#define WORLD_SPIN_SPEED_MAX_OUT   30000.0f
#define WORLD_SPIN_SPEED_MAX_IOUT  100.0f

/* ---------------- pitch 参数 ---------------- */

#define GIMBAL_PITCH_ANGLE_KP        3.0f
#define GIMBAL_PITCH_ANGLE_KI        0.0f
#define GIMBAL_PITCH_ANGLE_KD        0.2f
#define GIMBAL_PITCH_ANGLE_MAX_OUT   30000.0f
#define GIMBAL_PITCH_ANGLE_MAX_IOUT  0.0f

#define GIMBAL_PITCH_SPEED_KP        230.0f
#define GIMBAL_PITCH_SPEED_KI        1.0f
#define GIMBAL_PITCH_SPEED_KD        0.0f
#define GIMBAL_PITCH_SPEED_MAX_OUT   30000.0f
#define GIMBAL_PITCH_SPEED_MAX_IOUT  0.0f

/* ---------------- yaw ecd text 参数 ---------------- */

#define GIMBAL_ECD_KP            70.0f
#define GIMBAL_ECD_KI            0.0f
#define GIMBAL_ECD_KD            0.0f
#define GIMBAL_ECD_MAX_OUT       15000.0f
#define GIMBAL_ECD_MAX_IOUT      0.0f

#define KALMAN_YAW_Q 0.01f
#define KALMAN_YAW_R 0.1f

volatile fp32 gimbal_rel_angle_deg = 0.0f;

#define PAI  3.1415926535f

#define AIMBOT_BULLET_SPEED_DEFAULT 25.0f

#define CONTROL_HALF  660.0f
#define CONTROL_ALL  1320.0f
#define PITCH_UP_ECD  6000
#define PITCH_DOWN_ECD  6650

#define CONTROL_YAW_LINGMIN    0.0015
#define CONTROL_PITCH_LINGMIN  0.004

#define YAW_DEADBAND       15
#define PITCH_DEADBAND     15

#define PITCH_ZERO_ECD      6325.0f
#define YAW_ZERO_ECD        8.0f

#define YAW_NORMAL   0
#define YAW_FOLLOW   1
#define YAW_SPIN     2
#define YAW_TEXT     3

//积分漂移
#define YAW_ANCHOR_GAIN   0.5f     /* 1/s，静止锚定增益，先 0.5 */
#define YAW_ANCHOR_SIGN   1.0f     /* 方向不对时改成 -1.0f */

static uint16_t yaw_last_ecd = 0;
static fp32 yaw_cont_angle = 0.0f;

gimbal_motor_t gimbal_motor ;

static fp32 gimbal_wrap_deg(fp32 angle)
{
    while (angle > 180.0f)
        angle -= 360.0f;
    while (angle < -180.0f)
        angle += 360.0f;
    return angle;
}

static int16_t gimbal_current_limit(fp32 current)
{
    if (current > 32767.0f)  return 32767;
    if (current < -32768.0f) return -32768;
    return (int16_t)current;
}

static void gimbal_clear_all_pid(void)
{
    PID_clear(&gimbal_motor.gimbal_yaw_angle_pid);
    PID_clear(&gimbal_motor.gimbal_yaw_speed_pid);
    PID_clear(&gimbal_motor.gimbal_pitch_angle_pid);
    PID_clear(&gimbal_motor.gimbal_pitch_speed_pid);
    PID_clear(&gimbal_motor.world_follow_angle_pid);
    PID_clear(&gimbal_motor.world_follow_speed_pid);
    PID_clear(&gimbal_motor.world_spin_angle_pid);
    PID_clear(&gimbal_motor.world_spin_speed_pid);
}

extern void gimbal_motor_init(gimbal_motor_t *gimbal_motor_init)
{
    uint32_t wait_ms = 500;

    gimbal_motor_init->chassis_RC = get_remote_control_point();
	
    gimbal_motor_init->gimbal_yaw_measure = get_gimbal_motor_measure_point(0);
    gimbal_motor_init->gimbal_pitch_measure = get_gimbal_motor_measure_point(1);

	gimbal_motor_init -> target_angle = 0;
	gimbal_motor_init -> target_ecd = PITCH_ZERO_ECD;


//以下PID初始化	
    const fp32 WORLD_FOLLOW_ANGLE_PID[3] ={WORLD_FOLLOW_ANGLE_KP, WORLD_FOLLOW_ANGLE_KI, WORLD_FOLLOW_ANGLE_KD};
    const fp32 WORLD_FOLLOW_SPEED_PID[3] ={WORLD_FOLLOW_SPEED_KP, WORLD_FOLLOW_SPEED_KI, WORLD_FOLLOW_SPEED_KD};
    const fp32 WORLD_SPIN_ANGLE_PID[3] ={WORLD_SPIN_ANGLE_KP, WORLD_SPIN_ANGLE_KI, WORLD_SPIN_ANGLE_KD};
    const fp32 WORLD_SPIN_SPEED_PID[3] ={WORLD_SPIN_SPEED_KP, WORLD_SPIN_SPEED_KI, WORLD_SPIN_SPEED_KD};
	
	
	const fp32 GIMBAL_YAW_ANGLE_PID[3] ={GIMBAL_YAW_ANGLE_KP,GIMBAL_YAW_ANGLE_KI,GIMBAL_YAW_ANGLE_KD};
	const fp32 GIMBAL_YAW_SPEED_PID[3] ={GIMBAL_YAW_SPEED_KP,GIMBAL_YAW_SPEED_KI,GIMBAL_YAW_SPEED_KD};
	
	const fp32 GIMBAL_PITCH_ANGLE_PID[3]={GIMBAL_PITCH_ANGLE_KP,GIMBAL_PITCH_ANGLE_KI,GIMBAL_PITCH_ANGLE_KD};
	const fp32 GIMBAL_PITCH_SPEED_PID[3]={GIMBAL_PITCH_SPEED_KP,GIMBAL_PITCH_SPEED_KI,GIMBAL_PITCH_SPEED_KD};
	
	const fp32 GIMBAL_ECD_PID[3] = {GIMBAL_ECD_KP,GIMBAL_ECD_KI,GIMBAL_ECD_KD};

    PID_init(&gimbal_motor_init->gimbal_yaw_angle_pid, PID_POSITION, GIMBAL_YAW_ANGLE_PID, GIMBAL_YAW_ANGLE_MAX_OUT, GIMBAL_YAW_ANGLE_MAX_IOUT);
    PID_init(&gimbal_motor_init->gimbal_yaw_speed_pid, PID_POSITION, GIMBAL_YAW_SPEED_PID,GIMBAL_YAW_SPEED_MAX_OUT, GIMBAL_YAW_SPEED_MAX_IOUT);
	PID_init(&gimbal_motor_init->world_follow_angle_pid, PID_POSITION, WORLD_FOLLOW_ANGLE_PID,WORLD_FOLLOW_ANGLE_MAX_OUT, WORLD_FOLLOW_ANGLE_MAX_IOUT);
    PID_init(&gimbal_motor_init->world_follow_speed_pid, PID_POSITION, WORLD_FOLLOW_SPEED_PID,WORLD_FOLLOW_SPEED_MAX_OUT, WORLD_FOLLOW_SPEED_MAX_IOUT);
	PID_init(&gimbal_motor_init->world_spin_angle_pid, PID_POSITION, WORLD_SPIN_ANGLE_PID,WORLD_SPIN_ANGLE_MAX_OUT, WORLD_SPIN_ANGLE_MAX_IOUT);
    PID_init(&gimbal_motor_init->world_spin_speed_pid, PID_POSITION, WORLD_SPIN_SPEED_PID,WORLD_SPIN_SPEED_MAX_OUT, WORLD_SPIN_SPEED_MAX_IOUT);
	
    PID_init(&gimbal_motor_init->gimbal_pitch_angle_pid, PID_POSITION, GIMBAL_PITCH_ANGLE_PID,GIMBAL_PITCH_ANGLE_MAX_OUT, GIMBAL_PITCH_ANGLE_MAX_IOUT);
    PID_init(&gimbal_motor_init->gimbal_pitch_speed_pid, PID_POSITION, GIMBAL_PITCH_SPEED_PID,GIMBAL_PITCH_SPEED_MAX_OUT, GIMBAL_PITCH_SPEED_MAX_IOUT);
	
	PID_init(&gimbal_motor_init->gimbal_text_pid, PID_POSITION, GIMBAL_ECD_PID,GIMBAL_ECD_MAX_OUT, GIMBAL_ECD_MAX_IOUT); 
	
    Kalman1D_Init(&gimbal_motor_init->yaw_kalman, 0,0,KALMAN_YAW_Q, KALMAN_YAW_R);

	while (gimbal_motor_init->gimbal_yaw_measure->ecd == 0 && wait_ms > 0)
    {
        osDelay(1);
        wait_ms--;
    }
    {
        /* 以 YAW_ZERO_ECD(4100) 作为炮口与车头对正的机械零点 */
        int32_t init_delta = (int32_t)gimbal_motor_init->gimbal_yaw_measure->ecd
                           - (int32_t)YAW_ZERO_ECD;
        if (init_delta > 4096)       init_delta -= 8192;
        else if (init_delta < -4096) init_delta += 8192;
        yaw_cont_angle = (fp32)init_delta * 360.0f / 8192.0f;
    }
    yaw_last_ecd = gimbal_motor_init->gimbal_yaw_measure->ecd;
	
}


extern void gimbal_motor_pitch(gimbal_motor_t*gimbal_motor_pitch)
{	
	
	gimbal_motor_pitch->ref_pitch_angle = (fp32)gimbal_motor_pitch->gimbal_pitch_measure -> ecd; //0到90
	fp32 control_ecd = gimbal_motor_pitch ->chassis_RC ->rc.ch [1] * CONTROL_PITCH_LINGMIN;
	if(gimbal_motor_pitch ->chassis_RC ->rc.ch [1] < PITCH_DEADBAND && -PITCH_DEADBAND < gimbal_motor_pitch ->chassis_RC ->rc.ch [1])   control_ecd = 0;
	
	gimbal_motor_pitch -> target_ecd -= control_ecd ;
	
	if(gimbal_motor_pitch -> target_ecd >= PITCH_DOWN_ECD)    gimbal_motor_pitch -> target_ecd = PITCH_DOWN_ECD;
	if(gimbal_motor_pitch -> target_ecd <= PITCH_UP_ECD)    gimbal_motor_pitch -> target_ecd = PITCH_UP_ECD;

//	gimbal_motor_pitch->set_pitch_angle = (( - (gimbal_motor_pitch->chassis_RC->rc.ch[1]) + CONTROL_HALF )* (PITCH_DOWN_ECD - PITCH_UP_ECD) / CONTROL_ALL) + PITCH_UP_ECD;//上6000，下6650
		
	gimbal_motor_pitch->set_pitch_speed =   //pitch速度设置（角度的pid计算赋值）
		PID_calc(&gimbal_motor_pitch->gimbal_pitch_angle_pid,gimbal_motor_pitch->ref_pitch_angle,gimbal_motor_pitch->target_ecd);
	gimbal_motor_pitch->ref_pitch_speed = gimbal_motor_pitch ->gimbal_pitch_measure -> speed_rpm;//pitch的反馈速度
		
	gimbal_motor_pitch ->given_pitch_current =//pitch的电流设置（set和ref速度的pid计算）
		PID_calc(&gimbal_motor_pitch->gimbal_pitch_speed_pid,gimbal_motor_pitch->ref_pitch_speed,gimbal_motor_pitch->set_pitch_speed);

	 CAN_cmd_pitch_can2(gimbal_motor_pitch ->given_pitch_current);
	
}

static void gimbal_update_relative_angle(gimbal_motor_t *m)
{
    int32_t delta = (int32_t)m->gimbal_yaw_measure->ecd - (int32_t)yaw_last_ecd;
//	if(delta >-50&&delta<50)     delta = 0;
		
    if (delta > 4096)        delta -= 8192;
    else if (delta < -4096)        delta += 8192;

    yaw_cont_angle += (fp32)delta * 360.0f / 8192.0f;//差值ecd换算角度
    yaw_last_ecd = m->gimbal_yaw_measure->ecd;

    gimbal_rel_angle_deg = gimbal_wrap_deg(yaw_cont_angle);//算出的差值角度
}//云台和底盘差值角的计算和传输通道


void gimbal_yaw_control(gimbal_motor_t *gimbal_yaw_control,int i)
{
	
	const fp32 *angle = get_INS_angle_point();
	const fp32 *gyro = get_gyro_data_point();
	
	static uint8_t yaw_anchor_on  = 0;
	static fp32    yaw_anchor_rel = 0.0f;   /* 进入静止时的编码器相对角(deg) */
    static uint16_t still_cnt = 0;
	
    Kalman1D_Update(&gimbal_yaw_control->yaw_kalman, angle[0]);

	int16_t ch = gimbal_yaw_control->chassis_RC->rc.ch[0];

	if (ch > -YAW_DEADBAND && ch < YAW_DEADBAND && fabsf(gimbal_yaw_control->gimbal_yaw_speed) < 0.02f)
    {
        if (still_cnt < 60000) still_cnt++;
    }
    else
    {
        still_cnt = 0;
    }
	
	gimbal_yaw_control->gimbal_yaw_angle = gimbal_yaw_control->yaw_kalman.x;
	gimbal_yaw_control->gimbal_yaw_speed = gyro[2];
	gimbal_yaw_control ->gimbal_yaw_ecd = gimbal_yaw_control->gimbal_yaw_measure ->ecd ;

	
	fp32 control_angle = gimbal_yaw_control->chassis_RC->rc.ch[0] /660.0f * PAI * CONTROL_YAW_LINGMIN;//控制角换算成角度值PAI
	if(gimbal_yaw_control->chassis_RC->rc.ch[0] < YAW_DEADBAND && -YAW_DEADBAND < gimbal_yaw_control->chassis_RC->rc.ch[0])     control_angle = 0;
	
	gimbal_yaw_control -> target_angle -= control_angle ;//gimbal_work->chassis_RC->rc.ch[0] /660 * PAI;  // -PI到PI
		
	while(gimbal_yaw_control->target_angle >  PAI)  gimbal_yaw_control->target_angle -= 2*PAI;
	while(gimbal_yaw_control->target_angle < -PAI)  gimbal_yaw_control->target_angle += 2*PAI;
	
//****************补充积分漂移的处理*************************//
	
	if(i == YAW_FOLLOW && still_cnt > 100)
	 {
        if (!yaw_anchor_on)
        {
            yaw_anchor_on  = 1;
            yaw_anchor_rel = gimbal_rel_angle_deg;   /* 记下此刻相对角 */
        }
        else
        {
            fp32 rel_err = gimbal_wrap_deg(gimbal_rel_angle_deg - yaw_anchor_rel);

            if (fabsf(rel_err) > 10.0f)              /* 被人为/外力大幅转动，重新锚定，避免对拉 */
            {
                yaw_anchor_rel = gimbal_rel_angle_deg;
            }
            else
            {
                gimbal_yaw_control->target_angle -=
                    YAW_ANCHOR_SIGN * rel_err * 0.0174532925f * YAW_ANCHOR_GAIN * 0.001f * 80.0f;

                while (gimbal_yaw_control->target_angle >  PAI) gimbal_yaw_control->target_angle -= 2*PAI;
                while (gimbal_yaw_control->target_angle < -PAI) gimbal_yaw_control->target_angle += 2*PAI;
            }
        }
    }
	if(i == YAW_NORMAL && still_cnt > 100)
	 {
        if (!yaw_anchor_on)
        {
            yaw_anchor_on  = 1;
            yaw_anchor_rel = gimbal_rel_angle_deg;   /* 记下此刻相对角 */
        }
        else
        {
            fp32 rel_err = gimbal_wrap_deg(gimbal_rel_angle_deg - yaw_anchor_rel);

            if (fabsf(rel_err) > 10.0f)              /* 被人为/外力大幅转动，重新锚定，避免对拉 */
            {
                yaw_anchor_rel = gimbal_rel_angle_deg;
            }
            else
            {
                gimbal_yaw_control->target_angle -=
                    YAW_ANCHOR_SIGN * rel_err * 0.0174532925f * YAW_ANCHOR_GAIN * 0.001f * 2.0f;

                while (gimbal_yaw_control->target_angle >  PAI) gimbal_yaw_control->target_angle -= 2*PAI;
                while (gimbal_yaw_control->target_angle < -PAI) gimbal_yaw_control->target_angle += 2*PAI;
            }
        }
    }
		
    else
    {
        yaw_anchor_on = 0;
    }

//**********************************************************//

	fp32 error_angle = gimbal_yaw_control ->target_angle - gimbal_yaw_control -> gimbal_yaw_angle;
	if(error_angle > PAI)         error_angle = error_angle - 2*PAI;
	if(error_angle < -PAI)        error_angle = error_angle + 2*PAI;

	if(i == 0)//0是正常云台模式，1是底盘跟随，2是小陀螺,3是纯底盘
	{
		gimbal_yaw_control ->gimbal_yaw_speed_set = 
					PID_calc (&gimbal_yaw_control->gimbal_yaw_angle_pid ,
					gimbal_yaw_control ->gimbal_yaw_angle,
					gimbal_yaw_control ->gimbal_yaw_angle + error_angle);
							
		gimbal_yaw_control ->given_yaw_current = 
					PID_calc (&gimbal_yaw_control->gimbal_yaw_speed_pid,
					gimbal_yaw_control ->gimbal_yaw_speed,
					gimbal_yaw_control ->gimbal_yaw_speed_set );
		CAN_cmd_gimbal_motor(0,gimbal_yaw_control ->given_yaw_current, 0, 0);
	}
	else if(i == 1)
	{
		gimbal_yaw_control ->world_follow_speed_set = 
					PID_calc (&gimbal_yaw_control->world_follow_angle_pid ,
					gimbal_yaw_control ->gimbal_yaw_angle,
					gimbal_yaw_control ->gimbal_yaw_angle + error_angle);
					

		
		gimbal_yaw_control ->given_world_follow_current = 
					PID_calc (&gimbal_yaw_control->world_follow_speed_pid,
					gimbal_yaw_control ->gimbal_yaw_speed,
					gimbal_yaw_control ->world_follow_speed_set );
		CAN_cmd_gimbal_motor(0,gimbal_yaw_control ->given_world_follow_current, 0, 0);
	}
	else if(i == 2)
	{
		gimbal_yaw_control ->world_spin_speed_set = 
					PID_calc (&gimbal_yaw_control->world_spin_angle_pid ,
					gimbal_yaw_control ->gimbal_yaw_angle,
					gimbal_yaw_control ->gimbal_yaw_angle + error_angle);

		gimbal_yaw_control ->given_world_spin_current = 
					PID_calc (&gimbal_yaw_control->world_spin_speed_pid,
					gimbal_yaw_control ->gimbal_yaw_speed,
					gimbal_yaw_control ->world_spin_speed_set );
		CAN_cmd_gimbal_motor(0,gimbal_yaw_control ->given_world_spin_current, 0, 0);
	}
	else if(i == 3)
	{
		gimbal_yaw_control ->gimbal_text_ecd_set  = YAW_ZERO_ECD;
		fp32 error_ecd = gimbal_yaw_control ->gimbal_text_ecd_set - gimbal_yaw_control ->gimbal_yaw_ecd;
		if(error_ecd > 4096)   error_ecd -= 8192;
		if(error_ecd < -4096)   error_ecd += 8192;	
		
		gimbal_yaw_control ->given_text_current = 
				PID_calc (&gimbal_yaw_control->gimbal_text_pid,
			gimbal_yaw_control ->gimbal_yaw_ecd,
			gimbal_yaw_control ->gimbal_yaw_ecd + error_ecd);
		CAN_cmd_gimbal_motor(0,gimbal_yaw_control ->given_text_current, 0, 0);
//		CAN_cmd_gimbal_motor(0,0, 0, 0);

	}

}


//自瞄
static fp32 gimbal_wrap_pi(fp32 angle)
{
    while (angle > PAI)  angle -= 2.0f * PAI;
    while (angle < -PAI) angle += 2.0f * PAI;
    return angle;
}
static uint8_t gimbal_aimbot_requested(const gimbal_motor_t *g,
                                        chassis_mode_e mode)
{
    const vision_cmd_t *vc = get_vision_cmd_point();

    return mode == ROBOT_MODE_FOLLOW &&
           remote_control_allow() &&
           vc->control != 0U &&
           vision_cmd_is_fresh() &&
           vc->yaw >= -PAI && vc->yaw <= PAI &&
           vc->pitch >= -1.0f && vc->pitch <= 1.0f;
}
//yaw
static void gimbal_aimbot_yaw_control(gimbal_motor_t *g)
{
    const fp32 *angle = get_INS_angle_point();
    const fp32 *gyro  = get_gyro_data_point();
    fp32 error;

    g->gimbal_yaw_angle = angle[0];
    g->gimbal_yaw_speed = gyro[2];

    error = gimbal_wrap_pi(g->aimbot_target_yaw - g->gimbal_yaw_angle);
    g->world_follow_speed_set =
        PID_calc(&g->world_follow_angle_pid,
                 g->gimbal_yaw_angle,
                 g->gimbal_yaw_angle + error);
    g->given_world_follow_current =
        PID_calc(&g->world_follow_speed_pid,
                 g->gimbal_yaw_speed,
                 g->world_follow_speed_set);

    CAN_cmd_gimbal_motor(
        0, gimbal_current_limit(g->given_world_follow_current), 0, 0);
}
//pitch
static void gimbal_aimbot_pitch_control(gimbal_motor_t *g)
{
    const fp32 *angle = get_INS_angle_point();
    fp32 angle_error;
    fp32 target_ecd;

    g->ref_pitch_angle = (fp32)g->gimbal_pitch_measure->ecd;
    g->ref_pitch_speed = (fp32)g->gimbal_pitch_measure->speed_rpm;

    angle_error = g->aimbot_target_pitch - angle[1];
    target_ecd = g->ref_pitch_angle - angle_error * (8192.0f / (2.0f * PAI));

    if (target_ecd > PITCH_DOWN_ECD) target_ecd = PITCH_DOWN_ECD;
    if (target_ecd < PITCH_UP_ECD)   target_ecd = PITCH_UP_ECD;
    g->target_ecd = target_ecd;

    g->set_pitch_speed =
        PID_calc(&g->gimbal_pitch_angle_pid,
                 g->ref_pitch_angle,
                 g->target_ecd);
    g->given_pitch_current =
        PID_calc(&g->gimbal_pitch_speed_pid,
                 g->ref_pitch_speed,
                 g->set_pitch_speed);

    CAN_cmd_pitch_can2(gimbal_current_limit(g->given_pitch_current));
}



void gimbal_task(void const *argument)
{
    static uint8_t aimbot_last_mode = 0;
    static uint8_t vision_feedback_div = 0;
    
    (void)argument;
    gimbal_motor_init(&gimbal_motor);
    gimbal_motor.aimbot_mode = 0;

    while (1)
    {
		chassis_mode_e mode;
		uint8_t control_allow;
        uint8_t aimbot_now;
        
        mode = robot_get_mode(gimbal_motor.chassis_RC);
        control_allow = remote_control_allow();
        aimbot_now = gimbal_aimbot_requested(&gimbal_motor, mode);
        if (aimbot_now != aimbot_last_mode)
        {
            gimbal_clear_all_pid();
            if (!aimbot_now)
            {
                gimbal_motor.target_angle = get_INS_angle_point()[0];
                gimbal_motor.target_ecd =
                    (fp32)gimbal_motor.gimbal_pitch_measure->ecd;
            }
            aimbot_last_mode = aimbot_now;
        }
        gimbal_motor.aimbot_mode = aimbot_now;
        
        if (aimbot_now)
        {
            const vision_cmd_t *vc = get_vision_cmd_point();
            gimbal_motor.aimbot_target_yaw = vc->yaw;
            gimbal_motor.aimbot_target_pitch = -vc->pitch;
        }
        if(!remote_control_allow())
        {
            gimbal_update_relative_angle(&gimbal_motor);
            CAN_cmd_pitch_can2(0);
            CAN_cmd_gimbal_motor(0,0,0,0);
        }
        else
        {

            switch (mode)//模式判断
            {
                case ROBOT_MODE_OFF:
                
                    CAN_cmd_pitch_can2(0);
                    CAN_cmd_gimbal_motor(0,0, 0, 0);
                    gimbal_update_relative_angle(&gimbal_motor);
                
                    break;
                
                case ROBOT_MODE_NORMAL://云台加底盘
                
                    gimbal_motor_pitch(&gimbal_motor);
                    gimbal_update_relative_angle(&gimbal_motor);			
                    gimbal_yaw_control(&gimbal_motor,YAW_NORMAL);
				
                    break;
                

                case ROBOT_MODE_CHASSIS_TURN://纯底盘（弹道测试版）
                    
                    gimbal_motor_pitch(&gimbal_motor);
                    gimbal_update_relative_angle(&gimbal_motor);
					gimbal_yaw_control(&gimbal_motor,YAW_TEXT);

                    break;
                
                case ROBOT_MODE_FOLLOW://底盘跟随
                    if (aimbot_now)
                    {
                        gimbal_aimbot_yaw_control(&gimbal_motor);
                        gimbal_aimbot_pitch_control(&gimbal_motor);
                    }
                    else
                    {
                        gimbal_motor_pitch(&gimbal_motor);
                        gimbal_yaw_control(&gimbal_motor,YAW_FOLLOW);
                    }
                    gimbal_update_relative_angle(&gimbal_motor);
                    break;
                
                case ROBOT_MODE_SPIN://小陀螺
                
                    gimbal_motor_pitch(&gimbal_motor);
                    gimbal_update_relative_angle(&gimbal_motor);
                    gimbal_yaw_control(&gimbal_motor,YAW_SPIN);
                    break;
                
                default:
                    break;
            }
        }
        if (++vision_feedback_div >= 40)
        {
            vision_feedback_div = 0;
            CAN_cmd_vision_quat(get_INS_quat_point());
            CAN_cmd_vision_feedback(AIMBOT_BULLET_SPEED_DEFAULT,
                                    gimbal_motor.aimbot_mode, 2, 0.0f);
        }

        // yaw 在 CAN1 0x1FF 第 2 槽（0x206），pitch 在 CAN2 0x1FF 第 1 槽

        vTaskDelay(1);
    }
}


const gimbal_motor_t *get_yaw_motor_point(void)
{
    return &gimbal_motor;
}

const gimbal_motor_t *get_pitch_motor_point(void)
{
    return &gimbal_motor;
}