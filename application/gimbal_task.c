#include "gimbal_task.h"
#include "IMU_HIPNUC.h"
#include "yaw_control.h"
#include "startup_guard.h"
#include "vofa.h"

static yaw_state_t yaw_ctrl;
static yaw_sample_t sample;

/* Keil Watch: write 1 to gimbal_capture_request to record one block.
 * Motor rates in rad/s. Outputs are CAN commands, not measured currents. */
typedef struct {
    uint32_t ms, mode;
    float yaw_set, yaw_rate, yaw_cmd;
    float pitch_set, pitch_rate, pitch_cmd;
} gimbal_trace_t;

volatile uint32_t gimbal_capture_request;
volatile uint32_t gimbal_capture_count;
volatile gimbal_trace_t gimbal_trace[512];

static void capture_gimbal(const gimbal_para_t *g)
{
    static uint8_t recording;
    volatile gimbal_trace_t *row;
    if (gimbal_capture_request)
    {
        gimbal_capture_count = 0;
        gimbal_capture_request = 0;
        recording = 1;
    }
    if (!recording) return;
    if (gimbal_capture_count >= sizeof(gimbal_trace) / sizeof(gimbal_trace[0]))
    {
        recording = 0;
        return;
    }
    row = &gimbal_trace[gimbal_capture_count];
    row->ms = HAL_GetTick();
    row->mode = g->gimbal_mode;
    row->yaw_set = g->gimbal_yaw_motor.rate_set;
    row->yaw_rate = g->gimbal_yaw_motor.rate;
    row->yaw_cmd = g->gimbal_yaw_motor.give_current;
    row->pitch_set = g->gimbal_pitch_motor.rate_set;
    row->pitch_rate = g->gimbal_pitch_motor.rate;
    row->pitch_cmd = g->gimbal_pitch_motor.give_current;
    ++gimbal_capture_count;
}

gimbal_para_t gimbal_para;

#define GIMBAL_YAW_MOTOR_ECD_SPEED_PID_KP				1500.0f
#define GIMBAL_YAW_MOTOR_ECD_SPEED_PID_KI				0.0f
#define GIMBAL_YAW_MOTOR_ECD_SPEED_PID_KD	 	     	0.0f
#define GIMBAL_YAW_MOTOR_ECD_SPEED_PID_MAX_OUT	    	25000.0f
#define GIMBAL_YAW_MOTOR_ECD_SPEED_PID_MAX_IOUT		0.0f

#define GIMBAL_YAW_MOTOR_ECD_ANGLE_PID_KP				20.0f
#define GIMBAL_YAW_MOTOR_ECD_ANGLE_PID_KI				0.0f
#define GIMBAL_YAW_MOTOR_ECD_ANGLE_PID_KD	 	     	0.0f
#define GIMBAL_YAW_MOTOR_ECD_ANGLE_PID_MAX_OUT	    	5000.0f
#define GIMBAL_YAW_MOTOR_ECD_ANGLE_PID_MAX_IOUT		0.0f

#define GIMBAL_PITCH_MOTOR_SPEED_PID_KP				1000.0f
#define GIMBAL_PITCH_MOTOR_SPEED_PID_KI				0.0f
#define GIMBAL_PITCH_MOTOR_SPEED_PID_KD	 	     	00.0f
#define GIMBAL_PITCH_MOTOR_SPEED_PID_MAX_OUT	    	30000.0f
#define GIMBAL_PITCH_MOTOR_SPEED_PID_MAX_IOUT		00.0f

#define GIMBAL_PITCH_MOTOR_ANGLE_PID_KP				300.0f
#define GIMBAL_PITCH_MOTOR_ANGLE_PID_KI				0.8f	
#define GIMBAL_PITCH_MOTOR_ANGLE_PID_KD	 	     	0.7f
#define GIMBAL_PITCH_MOTOR_ANGLE_PID_MAX_OUT	   50000.0f
#define GIMBAL_PITCH_MOTOR_ANGLE_PID_MAX_IOUT		5.0

#define AIMBOT_YAW_ANGLE_KP                 30.22f
#define AIMBOT_YAW_ANGLE_KI                 0.0f
#define AIMBOT_YAW_ANGLE_KD                 0.30f
#define AIMBOT_YAW_ANGLE_MAX_OUT            15000.0f
#define AIMBOT_YAW_ANGLE_MAX_IOUT           0.0f

#define AIMBOT_YAW_SPEED_KP                 3500.0f
#define AIMBOT_YAW_SPEED_KI                 0.0f
#define AIMBOT_YAW_SPEED_KD                 0.0f
#define AIMBOT_YAW_SPEED_MAX_OUT            30000.0f
#define AIMBOT_YAW_SPEED_MAX_IOUT           0.0f

static void gimbal_init(gimbal_para_t *gimbal_init_point);
static void gimbal_feed_back(gimbal_para_t *gimbal_feed_back_point);
static void gimbal_set_mode(gimbal_para_t *gimbal_set_mode_point);
static void gimbal_set_control(gimbal_para_t *gimbal_set_control_point);
static void gimbal_control_loop(gimbal_para_t *gimbal_control_loop_point);
static uint8_t gimbal_aimbot_requested(const gimbal_para_t *g);
static void gimbal_aimbot_control(gimbal_para_t *g);
static void gimbal_clear_pid_state(gimbal_para_t *g);


static fp32 Limit(fp32 set, fp32 max, fp32 min)
{
	if(set>max)
		set = max;
	else if(set<min)
		set = min;
	return set;
}

static fp32 gimbal_wrap_pi(fp32 angle)
{
	while (angle > PI)
		angle -= 2.0f * PI;
	while (angle < -PI)
		angle += 2.0f * PI;
	return angle;
}

static uint8_t gimbal_aimbot_requested(const gimbal_para_t *g)
{
	const vision_cmd_t *vc = get_vision_cmd_point();

	return ((g->gimbal_mode == GIMBAL_NORMAL_MOVE) ||
	        (g->gimbal_mode == GIMBAL_FOLLOW_YAW)) &&
	       remote_control_allow() &&
	       vc->control != 0U &&
	       vision_cmd_is_fresh() &&
	       vc->yaw >= -PI && vc->yaw <= PI &&
	       vc->pitch >= -1.0f && vc->pitch <= 1.0f;
}

static int16_t gimbal_current_limit(fp32 current)
{
	if (current > 32767.0f)
		return 32767;
	if (current < -32768.0f)
		return -32768;
	return (int16_t)current;
}

static void gimbal_clear_pid_state(gimbal_para_t *g)
{
	yaw_reset(&yaw_ctrl, &g->gimbal_yaw_motor_imu_angle_pid,
	          &g->gimbal_yaw_motor_imu_speed_pid);
	PID_clear(&g->gimbal_yaw_motor_ecd_angle_pid);
	PID_clear(&g->gimbal_yaw_motor_ecd_speed_pid);
	PID_clear(&g->gimbal_pitch_motor_angle_pid);
	PID_clear(&g->gimbal_pitch_motor_speed_pid);
	PID_clear(&g->aimbot_yaw_angle_pid);
	PID_clear(&g->aimbot_yaw_speed_pid);
	g->gimbal_yaw_motor.give_current = 0.0f;
	g->gimbal_pitch_motor.give_current = 0.0f;

	/* Hand the gimbal back at its present attitude. Otherwise manual normal
	 * mode would snap toward a pre-aim encoder target when vision releases. */
	g->gimbal_yaw_motor.angle_set = g->gimbal_yaw_motor.angle_accumulation;
	g->gimbal_yaw_motor.last_angle_set = g->gimbal_yaw_motor.angle_accumulation;
	g->gimbal_yaw_motor.imu_angle_set = g->gimbal_yaw_motor.imu_accumulation;
	g->gimbal_pitch_motor.angle_set = g->gimbal_pitch_motor.angle;
	g->gimbal_pitch_motor.last_angle_set = g->gimbal_pitch_motor.angle;
}

static void gimbal_aimbot_control(gimbal_para_t *g)
{
	const vision_cmd_t *vc = get_vision_cmd_point();
	const fp32 *angle = get_IMU_HIPNUC_angle_point();
	const fp32 *gyro = get_IMU_HIPNUC_gyro_point();
	fp32 error;
	fp32 angle_error;
	fp32 target_ecd;
	fp32 target_angle;

	g->aimbot_target_yaw = vc->yaw;
	g->aimbot_target_pitch = -vc->pitch;

	/* World-frame Yaw position loop followed by HIPNUC gyro rate loop. */
	error = gimbal_wrap_pi(g->aimbot_target_yaw - angle[0]);
	g->gimbal_yaw_motor.rate_set =
	    PID_calc(&g->aimbot_yaw_angle_pid, angle[0], angle[0] + error);
	g->gimbal_yaw_motor.give_current =
	    PID_calc(&g->aimbot_yaw_speed_pid, gyro[2],
	             g->gimbal_yaw_motor.rate_set);

	/* Convert the IMU pitch error to the current encoder target, then use
	 * this chassis version's tuned rad / rad/s pitch cascade. */
	angle_error = g->aimbot_target_pitch - angle[1];
	target_ecd = (fp32)g->gimbal_pitch_motor.gimbal_motor_point->ecd -
	             angle_error * (WHOLE_ROUND_6020_ECD / (2.0f * PI));
	target_ecd = Limit(target_ecd,
	                   GIMBAL_PITCH_MAX_ANGLE * WHOLE_ROUND_6020_ECD / (2.0f * PI),
	                   GIMBAL_PITCH_MIN_ANGLE * WHOLE_ROUND_6020_ECD / (2.0f * PI));
	g->aimbot_target_ecd = target_ecd;
	target_angle = target_ecd * (2.0f * PI) / WHOLE_ROUND_6020_ECD;

	g->gimbal_pitch_motor.rate_set =
	    PID_calc(&g->gimbal_pitch_motor_angle_pid,
	             g->gimbal_pitch_motor.angle, target_angle);
	g->gimbal_pitch_motor.give_current =
	    PID_calc(&g->gimbal_pitch_motor_speed_pid,
	             g->gimbal_pitch_motor.rate,
	             g->gimbal_pitch_motor.rate_set);

	g->gimbal_yaw_motor.give_current =
	    gimbal_current_limit(g->gimbal_yaw_motor.give_current);
	g->gimbal_pitch_motor.give_current =
	    gimbal_current_limit(g->gimbal_pitch_motor.give_current);
}

volatile fp32 x;

void gimbal_task(void const *argument)
{
    TickType_t wake;
    uint32_t last_vision_tx_ms = 0U;

    (void)argument;
    vTaskDelay(500);
    gimbal_init(&gimbal_para);
    gimbal_para.aimbot_mode = 0U;
    wake = xTaskGetTickCount();
    while(1)
    {
        uint8_t aimbot_now;
        uint32_t now_ms;

        gimbal_feed_back(&gimbal_para);
        gimbal_set_mode(&gimbal_para);

        aimbot_now = gimbal_aimbot_requested(&gimbal_para);
        if (aimbot_now != gimbal_para.aimbot_mode)
        {
            gimbal_clear_pid_state(&gimbal_para);
        }
        gimbal_para.aimbot_mode = aimbot_now;

        if (aimbot_now)
        {
            gimbal_aimbot_control(&gimbal_para);
        }
        else
        {
            gimbal_set_control(&gimbal_para);
            gimbal_control_loop(&gimbal_para);
        }

        {
            const gimbal_motor_t *yaw = &gimbal_para.gimbal_yaw_motor;
            const uint8_t encoder_mode = (gimbal_para.gimbal_mode == GIMBAL_NORMAL_MOVE);
            const uint8_t yaw_active = gimbal_para.aimbot_mode ||
                                       encoder_mode || yaw_ctrl.active;
            const float actual = encoder_mode ? yaw->angle_accumulation : yaw->imu_accumulation;
            const float target = encoder_mode ? yaw->angle_set : yaw_ctrl.target;
            vofa_yaw_sample(actual, yaw_active ? target : actual,
                            yaw_active ? yaw->rate_set : 0.0f,
                            yaw->rate, yaw->give_current,
                            gimbal_para.gimbal_remote_point->rc.ch[0],
                            gimbal_para.gimbal_mode,
                            (float)yaw->gimbal_motor_point->given_current,
                            sample.gyro_z, yaw_ctrl.base,
                            gimbal_para.gimbal_mode == GIMBAL_SPIN
                                ? (float)yaw_ctrl.release_active : 0.0f,
                            gimbal_para.gimbal_mode == GIMBAL_SPIN
                                ? yaw_ctrl.release_damp : 0.0f);
        }
        if(gimbal_para.aimbot_mode || gimbal_para.gimbal_mode != GIMBAL_NO_MOVE)
        {
            CAN_cmd_gimbal_yaw(gimbal_para.gimbal_yaw_motor.give_current);
					CAN_cmd_gimbal_pitch(0);
//					CAN_cmd_gimbal_pitch(gimbal_para.gimbal_pitch_motor.give_current);
//				
        }
        else
        {
            CAN_cmd_gimbal_yaw(0);
					CAN_cmd_gimbal_pitch(0);
					
        }

        now_ms = HAL_GetTick();
        if (last_vision_tx_ms == 0U ||
            (uint32_t)(now_ms - last_vision_tx_ms) >= 40U)
        {
            const volatile IMU_HIPNUC_data_t *imu = get_IMU_HIPNUC_data_point();
            fp32 quat[4];
            uint32_t frame;
            uint8_t i;

            do
            {
                frame = imu->frame_cnt;
                for (i = 0U; i < 4U; ++i)
                    quat[i] = imu->quat[i];
            } while (frame != imu->frame_cnt);

            last_vision_tx_ms = now_ms;
            CAN_cmd_vision_quat(quat);
            CAN_cmd_vision_feedback(AIMBOT_BULLET_SPEED_DEFAULT,
                                    gimbal_para.aimbot_mode, 2U, 0.0f);
        }

        capture_gimbal(&gimbal_para);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(YAW_TASK_MS));
    }
}

void gimbal_init(gimbal_para_t *gimbal_init_point)
{

	fp32 gimbal_yaw_motor_ecd_speed_kp_ki_kd[3] = {GIMBAL_YAW_MOTOR_ECD_SPEED_PID_KP, GIMBAL_YAW_MOTOR_ECD_SPEED_PID_KI, GIMBAL_YAW_MOTOR_ECD_SPEED_PID_KD};
	fp32 gimbal_yaw_motor_ecd_angle_kp_ki_kd[3] = {GIMBAL_YAW_MOTOR_ECD_ANGLE_PID_KP, GIMBAL_YAW_MOTOR_ECD_ANGLE_PID_KI, GIMBAL_YAW_MOTOR_ECD_ANGLE_PID_KD};

	fp32 gimbal_pitch_motor_speed_kp_ki_kd[3] = {GIMBAL_PITCH_MOTOR_SPEED_PID_KP, GIMBAL_PITCH_MOTOR_SPEED_PID_KI, GIMBAL_PITCH_MOTOR_SPEED_PID_KD};
	fp32 gimbal_pitch_motor_angle_kp_ki_kd[3] = {GIMBAL_PITCH_MOTOR_ANGLE_PID_KP, GIMBAL_PITCH_MOTOR_ANGLE_PID_KI, GIMBAL_PITCH_MOTOR_ANGLE_PID_KD};
	const fp32 aimbot_yaw_angle_gains[3] = {AIMBOT_YAW_ANGLE_KP, AIMBOT_YAW_ANGLE_KI, AIMBOT_YAW_ANGLE_KD};
	const fp32 aimbot_yaw_speed_gains[3] = {AIMBOT_YAW_SPEED_KP, AIMBOT_YAW_SPEED_KI, AIMBOT_YAW_SPEED_KD};

    const fp32 angle_gains[3] = {GIMBAL_YAW_MOTOR_IMU_ANGLE_PID_KP,
                                 GIMBAL_YAW_MOTOR_IMU_ANGLE_PID_KI,
                                 GIMBAL_YAW_MOTOR_IMU_ANGLE_PID_KD};
#if YAW_GYRO_SIGN == 0
    const fp32 rate_gains[3] = {GIMBAL_YAW_MOTOR_IMU_SPEED_PID_KP,
                                GIMBAL_YAW_MOTOR_IMU_SPEED_PID_KI,
                                GIMBAL_YAW_MOTOR_IMU_SPEED_PID_KD};
#else
    const fp32 rate_gains[3] = {YAW_GYRO_KP, YAW_GYRO_KI, YAW_GYRO_KD};
#endif

    gimbal_init_point->gimbal_remote_point = get_remote_control_point();
    gimbal_init_point->gimbal_ins_angle_point = get_IMU_HIPNUC_angle_point();

    gimbal_init_point->gimbal_yaw_motor.gimbal_motor_point = get_gimbal_motor_measure_point(0);
	gimbal_init_point->gimbal_pitch_motor.gimbal_motor_point = get_gimbal_motor_measure_point(1);

	PID_init(&gimbal_init_point->gimbal_yaw_motor_ecd_speed_pid, PID_POSITION, gimbal_yaw_motor_ecd_speed_kp_ki_kd, GIMBAL_YAW_MOTOR_ECD_SPEED_PID_MAX_OUT, GIMBAL_YAW_MOTOR_ECD_SPEED_PID_MAX_IOUT);
	PID_init(&gimbal_init_point->gimbal_yaw_motor_ecd_angle_pid, PID_POSITION, gimbal_yaw_motor_ecd_angle_kp_ki_kd, GIMBAL_YAW_MOTOR_ECD_ANGLE_PID_MAX_OUT, GIMBAL_YAW_MOTOR_ECD_ANGLE_PID_MAX_IOUT);

	PID_init(&gimbal_init_point->gimbal_pitch_motor_speed_pid, PID_POSITION, gimbal_pitch_motor_speed_kp_ki_kd, GIMBAL_PITCH_MOTOR_SPEED_PID_MAX_OUT, GIMBAL_PITCH_MOTOR_SPEED_PID_MAX_IOUT);
	PID_init(&gimbal_init_point->gimbal_pitch_motor_angle_pid, PID_POSITION, gimbal_pitch_motor_angle_kp_ki_kd, GIMBAL_PITCH_MOTOR_ANGLE_PID_MAX_OUT, GIMBAL_PITCH_MOTOR_ANGLE_PID_MAX_IOUT);

    PID_init(&gimbal_init_point->gimbal_yaw_motor_imu_speed_pid, PID_POSITION, rate_gains,
             GIMBAL_YAW_MOTOR_IMU_SPEED_PID_MAX_OUT,
             GIMBAL_YAW_MOTOR_IMU_SPEED_PID_MAX_IOUT);
    PID_init(&gimbal_init_point->gimbal_yaw_motor_imu_angle_pid, PID_POSITION, angle_gains,
             GIMBAL_YAW_MOTOR_IMU_ANGLE_PID_MAX_OUT,
             GIMBAL_YAW_MOTOR_IMU_ANGLE_PID_MAX_IOUT);

	PID_init(&gimbal_init_point->aimbot_yaw_angle_pid, PID_POSITION,
	         aimbot_yaw_angle_gains, AIMBOT_YAW_ANGLE_MAX_OUT,
	         AIMBOT_YAW_ANGLE_MAX_IOUT);
	PID_init(&gimbal_init_point->aimbot_yaw_speed_pid, PID_POSITION,
	         aimbot_yaw_speed_gains, AIMBOT_YAW_SPEED_MAX_OUT,
	         AIMBOT_YAW_SPEED_MAX_IOUT);

    gimbal_init_point->gimbal_yaw_motor.angle_set = GIMBAL_YAW_START_ANGLE;
	gimbal_init_point->gimbal_pitch_motor.angle_set = GIMBAL_PITCH_START_ANGLE;
	gimbal_init_point->gimbal_yaw_motor.angle_accumulation = 0;
	gimbal_init_point->aimbot_mode = 0U;
	gimbal_init_point->aimbot_target_yaw = 0.0f;
	gimbal_init_point->aimbot_target_pitch = 0.0f;
	gimbal_init_point->aimbot_target_ecd = (fp32)get_gimbal_motor_measure_point(1)->ecd;

}

//零点处理
fp32 gimbal_zero_crossing_operation(fp32 ref, fp32 last_ref, fp32 *angle_accumulation)
{
	//设圆上的数值顺时针递增
	if(ref-last_ref > PI) 				//逆时针过零
	{	
		ref = ref - 2.0f * PI;
	}
	else if(ref-last_ref < -PI)		//顺时针过零
	{
		ref = ref + 2.0f * PI;
	}
	*angle_accumulation += (ref - last_ref);
	return *angle_accumulation;
}

void get_yaw_ecd(gimbal_para_t *gimbal_get_yaw_real_ecd_point)
{
	gimbal_get_yaw_real_ecd_point->gimbal_yaw_motor.last_yaw_ecd = gimbal_get_yaw_real_ecd_point->gimbal_yaw_motor.yaw_ecd;
	gimbal_get_yaw_real_ecd_point->gimbal_yaw_motor.yaw_ecd = gimbal_get_yaw_real_ecd_point->gimbal_yaw_motor.gimbal_motor_point->ecd - GIMBAL_YAW_START_ECD;
	if(gimbal_get_yaw_real_ecd_point->gimbal_yaw_motor.yaw_ecd < 0)
	{
		gimbal_get_yaw_real_ecd_point->gimbal_yaw_motor.yaw_ecd += WHOLE_ROUND_6020_ECD;
	}
}


static void gimbal_feed_back(gimbal_para_t *gimbal_feed_back_point)
{
    const volatile IMU_HIPNUC_data_t *imu = get_IMU_HIPNUC_data_point();
    do
    {
        sample.frame = imu->frame_cnt;
        sample.ms = imu->last_frame_ms;
        sample.valid = imu->data_valid;
        sample.yaw = imu->angle[0];
        sample.gyro_z = imu->gyro[2];
    } while (sample.frame != imu->frame_cnt);
    get_yaw_ecd(&gimbal_para);
	gimbal_feed_back_point->gimbal_yaw_motor.angle = (fp32)gimbal_feed_back_point->gimbal_yaw_motor.yaw_ecd * 2.0f * PI / WHOLE_ROUND_6020_ECD;
    gimbal_feed_back_point->gimbal_yaw_motor.rate = (fp32)gimbal_feed_back_point->gimbal_yaw_motor.gimbal_motor_point->speed_rpm * 2.0f * PI / 60.0f;

		gimbal_feed_back_point->gimbal_pitch_motor.angle = (fp32)gimbal_feed_back_point->gimbal_pitch_motor.gimbal_motor_point->ecd * 2.0f * PI / WHOLE_ROUND_6020_ECD;
	gimbal_feed_back_point->gimbal_pitch_motor.rate = (fp32)gimbal_feed_back_point->gimbal_pitch_motor.gimbal_motor_point->speed_rpm * 2.0f * PI / 60.0f;

	
    gimbal_feed_back_point->gimbal_yaw_motor.imu_angle = gimbal_feed_back_point->gimbal_ins_angle_point[0] + PI;

    gimbal_feed_back_point->gimbal_yaw_motor.angle_accumulation = gimbal_zero_crossing_operation(gimbal_feed_back_point->gimbal_yaw_motor.angle, gimbal_feed_back_point->gimbal_yaw_motor.last_angle, &gimbal_feed_back_point->gimbal_yaw_motor.angle_accumulation);
	gimbal_feed_back_point->gimbal_yaw_motor.imu_accumulation = gimbal_zero_crossing_operation(gimbal_feed_back_point->gimbal_yaw_motor.imu_angle, gimbal_feed_back_point->gimbal_yaw_motor.last_imu_angle, &gimbal_feed_back_point->gimbal_yaw_motor.imu_accumulation);

	gimbal_feed_back_point->gimbal_yaw_motor.last_angle = gimbal_feed_back_point->gimbal_yaw_motor.angle;
	gimbal_feed_back_point->gimbal_yaw_motor.last_imu_angle = gimbal_feed_back_point->gimbal_yaw_motor.imu_angle;
	gimbal_feed_back_point->gimbal_yaw_motor.last_angle_set = gimbal_feed_back_point->gimbal_yaw_motor.angle_set;
}

static void gimbal_set_mode(gimbal_para_t *gimbal_set_mode_point)
{
	gimbal_set_mode_point->gimbal_last_mode = gimbal_set_mode_point->gimbal_mode;
	if (!remote_control_allow())
	{
		gimbal_set_mode_point->gimbal_mode = GIMBAL_NO_MOVE;
	}
	else if(gimbal_set_mode_point->gimbal_remote_point->rc.s[0] == 3 && gimbal_set_mode_point->gimbal_remote_point->rc.s[1] == 3)
	{
		gimbal_set_mode_point->gimbal_mode = GIMBAL_NORMAL_MOVE;
	}
	else if(gimbal_set_mode_point->gimbal_remote_point->rc.s[0] == 3 && gimbal_set_mode_point->gimbal_remote_point->rc.s[1] == 2)
	{
		gimbal_set_mode_point->gimbal_mode = GIMBAL_FOLLOW_YAW;
	}
	else if(gimbal_set_mode_point->gimbal_remote_point->rc.s[0] == 3 && gimbal_set_mode_point->gimbal_remote_point->rc.s[1] == 1)
	{
		gimbal_set_mode_point->gimbal_mode = GIMBAL_SPIN;
	}
	else if(gimbal_set_mode_point->gimbal_remote_point->rc.s[0] == 1 && gimbal_set_mode_point->gimbal_remote_point->rc.s[1] == 1)
	{
		gimbal_set_mode_point->gimbal_mode = GIMBAL_NAVIGATION;
	}
	else
	{
		gimbal_set_mode_point->gimbal_mode = GIMBAL_NO_MOVE;
	}

}

//过冲滤波
void over_shoot_solve(fp32 *angle_set_ouput,fp32 last_angle_set,fp32 angle_ref,fp32 last_angle_ref)
{
	if(*angle_set_ouput < last_angle_set && angle_ref - last_angle_ref >= OVERSHOOT_DEAD_ZONE)
		*angle_set_ouput = angle_ref;
	else if(*angle_set_ouput > last_angle_set && angle_ref - last_angle_ref <= -OVERSHOOT_DEAD_ZONE)
		*angle_set_ouput = angle_ref;
}

void gimbal_mode_change_reset(gimbal_para_t *gimbal_mode_change_reset_point)
{
	if(gimbal_mode_change_reset_point->gimbal_mode != gimbal_mode_change_reset_point->gimbal_last_mode)
	{
		gimbal_mode_change_reset_point->gimbal_yaw_motor.angle_accumulation = gimbal_mode_change_reset_point->gimbal_yaw_motor.angle;
		gimbal_mode_change_reset_point->gimbal_yaw_motor.imu_accumulation = gimbal_mode_change_reset_point->gimbal_yaw_motor.imu_angle;
		gimbal_mode_change_reset_point->gimbal_yaw_motor.angle_set = gimbal_mode_change_reset_point->gimbal_yaw_motor.angle_accumulation;
		gimbal_mode_change_reset_point->gimbal_yaw_motor.imu_angle_set = gimbal_mode_change_reset_point->gimbal_yaw_motor.imu_angle;
	}
}

void gimbal_set_mode_no_move(gimbal_para_t *gimbal_set_mode_no_move_point)
{
	gimbal_set_mode_no_move_point->gimbal_mode = GIMBAL_NO_MOVE;
}

void gimbal_set_mode_normal_move(gimbal_para_t *gimbal_set_mode_normal_move_point)
{
	gimbal_mode_change_reset(gimbal_set_mode_normal_move_point);
	gimbal_set_mode_normal_move_point->gimbal_yaw_motor.angle_set += YAW_DIR * (fp32)gimbal_set_mode_normal_move_point->gimbal_remote_point->rc.ch[0] / 660.0f * YAW_SENSITIVITY;
	gimbal_set_mode_normal_move_point->gimbal_pitch_motor.angle_set += PITCH_DIR * (fp32)gimbal_set_mode_normal_move_point->gimbal_remote_point->rc.ch[1] / 660.0f * PITCH_SENSITIVITY;
	gimbal_set_mode_normal_move_point->gimbal_pitch_motor.angle_set = Limit(gimbal_set_mode_normal_move_point->gimbal_pitch_motor.angle_set, GIMBAL_PITCH_MAX_ANGLE, GIMBAL_PITCH_MIN_ANGLE);

	over_shoot_solve(&gimbal_set_mode_normal_move_point->gimbal_yaw_motor.angle_set,
	gimbal_set_mode_normal_move_point->gimbal_yaw_motor.last_angle_set,
	gimbal_set_mode_normal_move_point->gimbal_yaw_motor.angle,
	gimbal_set_mode_normal_move_point->gimbal_yaw_motor.last_angle);
}

void gimbal_follow_yaw_control_loop(gimbal_para_t *gimbal_follow_yaw_control_loop_point)		//陀螺仪写法
{
	gimbal_mode_change_reset(gimbal_follow_yaw_control_loop_point);
	gimbal_follow_yaw_control_loop_point->gimbal_pitch_motor.angle_set += PITCH_DIR * (fp32)gimbal_follow_yaw_control_loop_point->gimbal_remote_point->rc.ch[1] / 660.0f * PITCH_SENSITIVITY;
	gimbal_follow_yaw_control_loop_point->gimbal_pitch_motor.angle_set = Limit(gimbal_follow_yaw_control_loop_point->gimbal_pitch_motor.angle_set, GIMBAL_PITCH_MAX_ANGLE, GIMBAL_PITCH_MIN_ANGLE);

}

void gimbal_navigation_control_loop(gimbal_para_t *gimbal_navigation_control_loop_point)
{
	gimbal_mode_change_reset(gimbal_navigation_control_loop_point);
	gimbal_navigation_control_loop_point->gimbal_yaw_motor.imu_angle_set += YAW_DIR * (fp32)gimbal_navigation_control_loop_point->gimbal_remote_point->rc.ch[0] / 660.0f * YAW_SENSITIVITY;
	gimbal_navigation_control_loop_point->gimbal_pitch_motor.angle_set += PITCH_DIR * (fp32)gimbal_navigation_control_loop_point->gimbal_remote_point->rc.ch[1] / 660.0f * PITCH_SENSITIVITY;
	gimbal_navigation_control_loop_point->gimbal_pitch_motor.angle_set = Limit(gimbal_navigation_control_loop_point->gimbal_pitch_motor.angle_set, GIMBAL_PITCH_MAX_ANGLE, GIMBAL_PITCH_MIN_ANGLE);
}

static void gimbal_set_control(gimbal_para_t *gimbal_set_control_point)
{
	switch(gimbal_set_control_point->gimbal_mode)
	{
		case GIMBAL_NO_MOVE:
		gimbal_set_mode_no_move(&gimbal_para);
			break;
		case GIMBAL_NORMAL_MOVE:
			gimbal_set_mode_normal_move(&gimbal_para);
			break;
		case GIMBAL_FOLLOW_YAW:
			gimbal_follow_yaw_control_loop(&gimbal_para);
			break;
		case GIMBAL_SPIN:
			gimbal_follow_yaw_control_loop(&gimbal_para);
			break;
		case GIMBAL_NAVIGATION:
			gimbal_navigation_control_loop(&gimbal_para);
			break;
		default:
			break;
	}
}

static void gimbal_control_loop(gimbal_para_t *gimbal_control_loop_point)
{
	gimbal_para_t *g = gimbal_control_loop_point;
    if (g->gimbal_mode != g->gimbal_last_mode)
    {
        yaw_reset(&yaw_ctrl, &g->gimbal_yaw_motor_imu_angle_pid, &g->gimbal_yaw_motor_imu_speed_pid);
        PID_clear(&g->gimbal_yaw_motor_ecd_angle_pid);
        PID_clear(&g->gimbal_yaw_motor_ecd_speed_pid);
        PID_clear(&g->gimbal_pitch_motor_angle_pid);
        PID_clear(&g->gimbal_pitch_motor_speed_pid);
    }
    if (g->gimbal_mode == GIMBAL_NO_MOVE)
    {
        g->gimbal_yaw_motor.give_current = g->gimbal_pitch_motor.give_current = 0;
        return;
    }
    if(gimbal_control_loop_point->gimbal_mode == GIMBAL_NORMAL_MOVE)
	{
	gimbal_control_loop_point->gimbal_yaw_motor.rate_set = PID_calc(&gimbal_control_loop_point->gimbal_yaw_motor_ecd_angle_pid,
																	 gimbal_control_loop_point->gimbal_yaw_motor.angle_accumulation,
																 	 gimbal_control_loop_point->gimbal_yaw_motor.angle_set);
	gimbal_control_loop_point->gimbal_yaw_motor.give_current = PID_calc(&gimbal_control_loop_point->gimbal_yaw_motor_ecd_speed_pid,
																		 gimbal_control_loop_point->gimbal_yaw_motor.rate,
																		 gimbal_control_loop_point->gimbal_yaw_motor.rate_set);
		if(fabs(gimbal_control_loop_point->gimbal_yaw_motor.rate - gimbal_control_loop_point->gimbal_yaw_motor.rate_set) <= 1.3)
			gimbal_control_loop_point->gimbal_yaw_motor.give_current = 0;
	}
	else if(gimbal_control_loop_point->gimbal_mode == GIMBAL_FOLLOW_YAW ||
	        gimbal_control_loop_point->gimbal_mode == GIMBAL_SPIN ||
	        gimbal_control_loop_point->gimbal_mode == GIMBAL_NAVIGATION)
	{
        gimbal_motor_t *yaw = &g->gimbal_yaw_motor;
        /* Navigation keeps the radar gimbal world-locked: no RC YAW input. */
        float cmd = (g->gimbal_mode == GIMBAL_NAVIGATION) ? 0.0f :
                    yaw_stick_rate(g->gimbal_remote_point->rc.ch[0],
                                   YAW_DIR * YAW_SENSITIVITY / 0.003f);
        sample.spinning = (g->gimbal_mode == GIMBAL_SPIN);
        yaw_step(&yaw_ctrl, &g->gimbal_yaw_motor_imu_angle_pid, &g->gimbal_yaw_motor_imu_speed_pid,
                 &sample, HAL_GetTick(), cmd, yaw->rate);
        yaw->rate_set = g->gimbal_yaw_motor_imu_speed_pid.set;
        yaw->imu_angle_set = yaw->imu_accumulation + yaw_ctrl.lead;
        yaw->give_current = yaw_ctrl.output;
    }

	gimbal_control_loop_point->gimbal_pitch_motor.rate_set = PID_calc(&gimbal_control_loop_point->gimbal_pitch_motor_angle_pid,
																	 gimbal_control_loop_point->gimbal_pitch_motor.angle,
																 	 gimbal_control_loop_point->gimbal_pitch_motor.angle_set);

	gimbal_control_loop_point->gimbal_pitch_motor.give_current = PID_calc(&gimbal_control_loop_point->gimbal_pitch_motor_speed_pid,
																			 gimbal_control_loop_point->gimbal_pitch_motor.rate,
																			 gimbal_control_loop_point->gimbal_pitch_motor.rate_set);
}



fp32 get_gimbal_yaw_err_angle(void)
{
    /* Multi-turn position remains available to the gimbal PID. */
    return chassis_follow_angle(gimbal_para.gimbal_yaw_motor.angle);
}

gimbal_para_t *get_gimbal_para_point(void)
{
	return &gimbal_para;
}

uint8_t get_gimbal_mode(void)
{
	return gimbal_para.gimbal_mode;
}

uint8_t gimbal_aimbot_is_active(void)
{
	return gimbal_para.aimbot_mode;
}

