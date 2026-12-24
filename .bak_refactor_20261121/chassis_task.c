#include "chassis_task.h"
#include "can_receive.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "math.h"
#include "arm_math.h"

extern volatile fp32 gimbal_rel_angle_deg;   //炮台相对底盘角度

#define CHASSIS_DEG2RAD        0.0174532925f
#define SPIN_BASE_SPEED        20000.0f   // 小陀螺定速自转速度
#define YAW_REL_OFFSET_DEG     0.0f
#define YAW_REL_SIGN           1.0f
// 底盘跟随云台
#define CHASSIS_FOLLOW_KP         150.0f 
#define CHASSIS_FOLLOW_KI         0.0f
#define CHASSIS_FOLLOW_KD         0.0f
#define CHASSIS_FOLLOW_MAX_WZ     20000.0f 
#define CHASSIS_FOLLOW_DEADBAND   3.0f     // 角度死区
#define CHASSIS_FOLLOW_OFFSET_DEG 0.0f  
#define CHASSIS_FOLLOW_SIGN       1.0f
#define CHASSIS_VY_SIGN          (-1.0f)   // 左右平移方向
 

void chassis_move_normal(chassis_move_t *chassis_move_normal);
void chassis_spin_move(chassis_move_t *chassis_spin_move);
void chassis_follow_gimbal_move(chassis_move_t *chassis_follow_gimbal_move);
void motor_task(void const *argument);
void chassis_spin_gimbal_move(chassis_move_t *chassis_spin_gimbal_move);
static void chassis_mode(chassis_move_t	*motor_mode_set);

chassis_move_t chassis_move;

/* 记录上一次底盘模式：切换模式时清速度环积分 */
static chassis_mode_e chassis_mode_last = CHASSIS_NO_MOVE;

/* 摇杆中位死区 */
static int16_t chassis_rc_deadband(int16_t v)
{
	return (v > -15 && v < 15) ? 0 : v;
}

void chassis_mode(chassis_move_t	*motor_mode_set)
{
	
	if (motor_mode_set->chassis_RC == NULL)
	{
		CAN_cmd_chassis_motor(0,0,0,0);
		motor_mode_set->chassis_RC=get_remote_control_point();
		return;
    }
	
    
	if(motor_mode_set->chassis_RC->rc.s[1]==3)
	{
		motor_mode_set->chassis_mode =CHASSIS_NO_MOVE;//急停模式
	}
	else if(motor_mode_set->chassis_RC->rc.s[0]==2&&motor_mode_set->chassis_RC->rc.s[1]==2)
	{
		motor_mode_set->chassis_mode =SPIN_FOLLOW;//小陀螺
	}
	else if(motor_mode_set->chassis_RC->rc.s[0]==1&&motor_mode_set->chassis_RC->rc.s[1]==2)
	{
		motor_mode_set->chassis_mode =CHASSIS_FOLLOW_GIMBAL;//底盘跟随云台
	}
			else if(motor_mode_set->chassis_RC->rc.s[1]==2)
	{
		motor_mode_set->chassis_mode =CHASSIS_MOVE_NORMAL; // 固定模式
	}
	else if(motor_mode_set->chassis_RC->rc.s[0]==1&&motor_mode_set->chassis_RC->rc.s[1]==1)
	{
		motor_mode_set->chassis_mode =CHASSIS_MOVE_NORMAL;//运动模式
	}
    else if(motor_mode_set->chassis_RC->rc.s[0]==3&&motor_mode_set->chassis_RC->rc.s[1]==1)
    {
        motor_mode_set->chassis_mode =SPIN_FOLLOW_GIMBAL;//云台模式
    }   
	else 
	{
		motor_mode_set->chassis_mode =CHASSIS_NO_MOVE;//急停模式
	}


	if (motor_mode_set->chassis_mode != chassis_mode_last)
	{
		int j;
		for (j = 0; j < 4; j++)
			PID_clear(&motor_mode_set->motor_speed_pid[j]);
		chassis_mode_last = motor_mode_set->chassis_mode;
	}

	if (motor_mode_set->chassis_mode != CHASSIS_FOLLOW_GIMBAL)
		PID_clear(&motor_mode_set->chassis_angle_pid);

	if(	motor_mode_set->chassis_mode == CHASSIS_MOVE_NORMAL ||
		motor_mode_set->chassis_mode == SPIN_FOLLOW ||
		motor_mode_set->chassis_mode == CHASSIS_FOLLOW_GIMBAL ||
		motor_mode_set->chassis_mode == SPIN_FOLLOW_GIMBAL)
	{
		if (motor_mode_set->chassis_mode == SPIN_FOLLOW)
			chassis_spin_move(motor_mode_set);
		else if (motor_mode_set->chassis_mode == CHASSIS_FOLLOW_GIMBAL)
			chassis_follow_gimbal_move(motor_mode_set);
        else if (motor_mode_set->chassis_mode == SPIN_FOLLOW_GIMBAL)
			chassis_spin_gimbal_move(motor_mode_set);
		else
			chassis_move_normal(motor_mode_set);

		int i;
		for(i=0;i<4;i++)
		{
		chassis_move.motor_chassis[i].speed = chassis_move.motor_chassis[i].chassis_motor_measure->speed_rpm*3.1415926f * 19.0f * 2.0f / 60.0f ;


    	chassis_move.motor_chassis[i].give_current = (int16_t)PID_calc(&chassis_move.motor_speed_pid[i],
                     chassis_move.motor_chassis[i].speed,
    			     chassis_move.motor_chassis[i].speed_set);
		}
	
		CAN_cmd_chassis_motor(chassis_move.motor_chassis[0].give_current,
		                      chassis_move.motor_chassis[1].give_current,
		                      chassis_move.motor_chassis[2].give_current,
		                      chassis_move.motor_chassis[3].give_current);
		
	}//运动模式


	else if(motor_mode_set->chassis_mode ==CHASSIS_NO_MOVE)
	{
		int j;
		for(j=0;j<4;j++)
		{
			motor_mode_set->motor_chassis[j].speed_set=0;
			PID_clear(&motor_mode_set->motor_speed_pid[j]); 
		}
		CAN_cmd_chassis_motor(0,0,0,0);
	}//急停模式
}


void motor_init(chassis_move_t* motor_init)
{
	
	motor_init->chassis_RC=get_remote_control_point();

	int i;
	for(i=0;i<4;i++)
	{
			motor_init->motor_chassis[i].chassis_motor_measure=get_chassis_motor_measure_point(i);
            const fp32 a[3]={10,0.1f,0};
		    PID_init(&motor_init->motor_speed_pid[i],1,a,5000.0f,500.0f);
	}

	// 底盘跟随云台的角度环初始化
	const fp32 follow_pid[3] = {CHASSIS_FOLLOW_KP, CHASSIS_FOLLOW_KI, CHASSIS_FOLLOW_KD};
	PID_init(&motor_init->chassis_angle_pid, 1, follow_pid, CHASSIS_FOLLOW_MAX_WZ, 0.0f);
}


void chassis_move_normal(chassis_move_t *chassis_move_normal)
{
	
	float k = 0.6f;
	chassis_move_normal->vx=chassis_rc_deadband(chassis_move_normal->chassis_RC->rc.ch[3])*20.0f;
	chassis_move_normal->vy=chassis_rc_deadband(chassis_move_normal->chassis_RC->rc.ch[2])*20.0f*CHASSIS_VY_SIGN;
	chassis_move_normal->wz=chassis_rc_deadband(chassis_move_normal->chassis_RC->rc.ch[0])*20.0f;
	chassis_move_normal->motor_chassis[0].speed_set= - chassis_move_normal->vx*sinf(3.1415926f/4.0f) - chassis_move_normal->vy*cosf(3.1415926f/4.0f) + chassis_move_normal->wz*k;
	chassis_move_normal->motor_chassis[1].speed_set=   chassis_move_normal->vx*sinf(3.1415926f/4.0f) - chassis_move_normal->vy*cosf(3.1415926f/4.0f) + chassis_move_normal->wz*k;
	chassis_move_normal->motor_chassis[2].speed_set=   chassis_move_normal->vx*sinf(3.1415926f/4.0f) + chassis_move_normal->vy*cosf(3.1415926f/4.0f) + chassis_move_normal->wz*k;
	chassis_move_normal->motor_chassis[3].speed_set= - chassis_move_normal->vx*sinf(3.1415926f/4.0f) + chassis_move_normal->vy*cosf(3.1415926f/4.0f) + chassis_move_normal->wz*k;
}


// 小陀螺模式
void chassis_spin_move(chassis_move_t *chassis_spin_move)
{
	float k = 0.6f;
	float theta, vx_body, vy_body, vx_world, vy_world, wz_spin;

	// 定速自转
	wz_spin = SPIN_BASE_SPEED;

    //以炮台为正前方
	vx_body = chassis_rc_deadband(chassis_spin_move->chassis_RC->rc.ch[3]) * 20.0f;
	vy_body = chassis_rc_deadband(chassis_spin_move->chassis_RC->rc.ch[2]) * 20.0f * CHASSIS_VY_SIGN;

	// 炮台相对底盘角度
	theta = (gimbal_rel_angle_deg - YAW_REL_OFFSET_DEG) * YAW_REL_SIGN * CHASSIS_DEG2RAD;
	chassis_spin_move->chassis_yaw = gimbal_rel_angle_deg;   // 底盘本次读到的炮台相对角
	chassis_spin_move->chassis_relative_angle = theta;
	vx_world = vx_body * cosf(theta) - vy_body * sinf(theta);
	vy_world = vx_body * sinf(theta) + vy_body * cosf(theta);

	chassis_spin_move->vx = vx_world;
	chassis_spin_move->vy = vy_world;
	chassis_spin_move->wz = wz_spin;

	chassis_spin_move->motor_chassis[0].speed_set = - vx_world*sinf(3.1415926f/4.0f) - vy_world*cosf(3.1415926f/4.0f) + wz_spin*k;
	chassis_spin_move->motor_chassis[1].speed_set =   vx_world*sinf(3.1415926f/4.0f) - vy_world*cosf(3.1415926f/4.0f) + wz_spin*k;
	chassis_spin_move->motor_chassis[2].speed_set =   vx_world*sinf(3.1415926f/4.0f) + vy_world*cosf(3.1415926f/4.0f) + wz_spin*k;
	chassis_spin_move->motor_chassis[3].speed_set = - vx_world*sinf(3.1415926f/4.0f) + vy_world*cosf(3.1415926f/4.0f) + wz_spin*k;
}


// 底盘跟随云台模式
void chassis_follow_gimbal_move(chassis_move_t *chassis_follow_gimbal_move)
{
	float k = 0.6f;
	float vx, vy, vx_world, vy_world, theta, err_deg, wz_follow;

	vx = chassis_rc_deadband(chassis_follow_gimbal_move->chassis_RC->rc.ch[3]) * 20.0f;
	vy = chassis_rc_deadband(chassis_follow_gimbal_move->chassis_RC->rc.ch[2]) * 20.0f * CHASSIS_VY_SIGN;

	//和 (3,1) 云台模式一致以云台朝向为行动方向
	theta = (gimbal_rel_angle_deg - YAW_REL_OFFSET_DEG) * YAW_REL_SIGN * CHASSIS_DEG2RAD;
	vx_world = vx * cosf(theta) - vy * sinf(theta);
	vy_world = vx * sinf(theta) + vy * cosf(theta);

	err_deg = (CHASSIS_FOLLOW_OFFSET_DEG - gimbal_rel_angle_deg) * CHASSIS_FOLLOW_SIGN;

	// 角度环
	if (err_deg > CHASSIS_FOLLOW_DEADBAND || err_deg < -CHASSIS_FOLLOW_DEADBAND)
		wz_follow = PID_calc(&chassis_follow_gimbal_move->chassis_angle_pid,
		                     gimbal_rel_angle_deg * CHASSIS_FOLLOW_SIGN,
		                     CHASSIS_FOLLOW_OFFSET_DEG * CHASSIS_FOLLOW_SIGN);
	else
	{
		PID_clear(&chassis_follow_gimbal_move->chassis_angle_pid);
		wz_follow = 0.0f;
	}

	if (wz_follow > CHASSIS_FOLLOW_MAX_WZ)        wz_follow = CHASSIS_FOLLOW_MAX_WZ;
	else if (wz_follow < -CHASSIS_FOLLOW_MAX_WZ)  wz_follow = -CHASSIS_FOLLOW_MAX_WZ;

	chassis_follow_gimbal_move->chassis_yaw = gimbal_rel_angle_deg;                   // 炮台相对角
	chassis_follow_gimbal_move->chassis_relative_angle = err_deg * CHASSIS_DEG2RAD;    // 角度误差
	chassis_follow_gimbal_move->vx = vx_world;
	chassis_follow_gimbal_move->vy = vy_world;
	chassis_follow_gimbal_move->wz = wz_follow;

	chassis_follow_gimbal_move->motor_chassis[0].speed_set = - vx_world*sinf(3.1415926f/4.0f) - vy_world*cosf(3.1415926f/4.0f) + wz_follow*k;
	chassis_follow_gimbal_move->motor_chassis[1].speed_set =   vx_world*sinf(3.1415926f/4.0f) - vy_world*cosf(3.1415926f/4.0f) + wz_follow*k;
	chassis_follow_gimbal_move->motor_chassis[2].speed_set =   vx_world*sinf(3.1415926f/4.0f) + vy_world*cosf(3.1415926f/4.0f) + wz_follow*k;
	chassis_follow_gimbal_move->motor_chassis[3].speed_set = - vx_world*sinf(3.1415926f/4.0f) + vy_world*cosf(3.1415926f/4.0f) + wz_follow*k;
}
//速度赋值

//云台模式（不自转的小陀螺）
void chassis_spin_gimbal_move(chassis_move_t *chassis_spin_gimbal_move)
{
	float k = 0.6f;
	float theta, vx_body, vy_body, vx_world, vy_world, wz_spin;

	// 定速自转
	wz_spin = 0;

    //以炮台为正前方
	vx_body = chassis_rc_deadband(chassis_spin_gimbal_move->chassis_RC->rc.ch[3]) * 20.0f;
	vy_body = chassis_rc_deadband(chassis_spin_gimbal_move->chassis_RC->rc.ch[2]) * 20.0f * CHASSIS_VY_SIGN;

	// 炮台相对底盘角度
	theta = (gimbal_rel_angle_deg - YAW_REL_OFFSET_DEG) * YAW_REL_SIGN * CHASSIS_DEG2RAD;
	chassis_spin_gimbal_move->chassis_yaw = gimbal_rel_angle_deg;   // 底盘本次读到的炮台相对角
	chassis_spin_gimbal_move->chassis_relative_angle = theta;
	vx_world = vx_body * cosf(theta) - vy_body * sinf(theta);
	vy_world = vx_body * sinf(theta) + vy_body * cosf(theta);

	chassis_spin_gimbal_move->vx = vx_world;
	chassis_spin_gimbal_move->vy = vy_world;
	chassis_spin_gimbal_move->wz = wz_spin;

	chassis_spin_gimbal_move->motor_chassis[0].speed_set = - vx_world*sinf(3.1415926f/4.0f) - vy_world*cosf(3.1415926f/4.0f) + wz_spin*k;
	chassis_spin_gimbal_move->motor_chassis[1].speed_set =   vx_world*sinf(3.1415926f/4.0f) - vy_world*cosf(3.1415926f/4.0f) + wz_spin*k;
	chassis_spin_gimbal_move->motor_chassis[2].speed_set =   vx_world*sinf(3.1415926f/4.0f) + vy_world*cosf(3.1415926f/4.0f) + wz_spin*k;
	chassis_spin_gimbal_move->motor_chassis[3].speed_set = - vx_world*sinf(3.1415926f/4.0f) + vy_world*cosf(3.1415926f/4.0f) + wz_spin*k;
}

void motor_task(void const * argument)
{
	motor_init(&chassis_move);

	while(1)
	{
		chassis_mode(&chassis_move);
		vTaskDelay(5);
	}
	
}





