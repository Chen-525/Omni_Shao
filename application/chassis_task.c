#include "chassis_task.h"
#include "can_receive.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "math.h"

extern volatile fp32 gimbal_rel_angle_deg;

#define CHASSIS_DEG2RAD          0.0174532925f//角度转化为弧度

#define CHASSIS_VX_GAIN          20.0f//摇杆对电流控制灵敏度
#define CHASSIS_TURN_GAIN        20.0f//底盘旋转灵敏度

#define CHASSIS_SPIN_BASE_SPEED       10000.0f//小陀螺模式下基础旋转速度     公式：Wz = W0 + Asin(2PI*Ft)
#define CHASSIS_SPIN_A           4000.0f//速度变化幅度
#define CHASSIS_SPIN_F           0.50f//速度变化频率
#define PAI  3.1415926535f
#define CHASSIS_WZ_GAIN          1.45f//底盘旋转速度系数（同时作用于跟随模式与小陀螺模式）



#define CHASSIS_VX_SIGN          (-1.0f)
#define CHASSIS_VY_SIGN          (-1.0f)
#define CHASSIS_REL_SIGN         (1.0f)

#define CHASSIS_FOLLOW_KP        45.0f//kp大小
#define CHASSIS_FOLLOW_KI        0.0f
#define CHASSIS_FOLLOW_KD        0.0f
#define CHASSIS_FOLLOW_MAX_OUT    20000.0f//旋转时输出限幅
#define CHASSIS_FOLLOW_MAX_IOUT    2000.0f

#define CHASSIS_FOLLOW_SIGN      (1.0f)//控制出现误差时正反转
#define CHASSIS_FOLLOW_DEADBAND  0.50f//底盘与云台死区大小定义

#define CHASSIS_SPEED_KP         10.0f
#define CHASSIS_SPEED_KI         0.05f
#define CHASSIS_SPEED_KD         0.00f
#define CHASSIS_SPEED_MAX_OUT    15000.0f
#define CHASSIS_SPEED_MAX_IOUT   3000.0f


#define CHASSIS_SQRT2_HALF       0.70710678f//麦轮45度平移项系数
#define CHASSIS_STOP_DEADBAND    5.0f

#define CHASSIS_RC_DEADBAND      15.0f//摇杆死区（满行程为660）

static chassis_move_t chassis;

static fp32 spin_phase_rad = 0.0f;
static uint32_t spin_last_tick = 0;

static int16_t rc_deadband(int16_t value)
{
    return (value > -CHASSIS_RC_DEADBAND && value < CHASSIS_RC_DEADBAND) ? 0 : value;//除pitch轴外摇杆死区
}
//0右1左


chassis_mode_e robot_get_mode(const volatile RC_ctrl_t *rc)//只读的可随时更新的RC_ctrl_t *rc
{
    if (rc == NULL)
        return ROBOT_MODE_OFF;//整机在无遥控连接时急停

    // 断电
    if (rc->rc.s[1] == 2)//左边拨到最低
        return ROBOT_MODE_OFF;//整机急停

    //模式一/二/三
    if (rc->rc.s[1] == 1)//左边拨杆最高时
    {
        if (rc->rc.s[0] == 3)//右侧拨杆在中间
            return ROBOT_MODE_NORMAL;//底盘只平移不旋转
        if (rc->rc.s[0] == 2)//右侧拨杆在最下面
            return ROBOT_MODE_CHASSIS_TURN;//只有底盘通电（底盘可平移与旋转）
        if (rc->rc.s[0] == 1)//右侧拨杆在最上面
            return ROBOT_MODE_FOLLOW;//底盘跟随
    }

    //小陀螺
    if (rc->rc.s[0] == 3 && rc->rc.s[1] == 3)//中中小陀螺
        return ROBOT_MODE_SPIN;//小陀螺

    return ROBOT_MODE_OFF;
}
//拨杆控制模式：左下急停，上上底盘跟随，上中平移，上下云台断电，中中小陀螺

static void chassis_init(void)
	
{
    const fp32 speed_pid[3] = {CHASSIS_SPEED_KP, CHASSIS_SPEED_KI, CHASSIS_SPEED_KD};//速度环参数
    const fp32 follow_pid[3] = {CHASSIS_FOLLOW_KP,CHASSIS_FOLLOW_KI,CHASSIS_FOLLOW_KD};//位置环参数
    int i;

    chassis.chassis_RC = get_remote_control_point();
    chassis.chassis_mode = ROBOT_MODE_OFF;

    for (i = 0; i < 4; i++)
    {
        chassis.motor_chassis[i].chassis_motor_measure = get_chassis_motor_measure_point(i);//取用指针
        chassis.motor_chassis[i].speed = 0.0f;
        chassis.motor_chassis[i].speed_set = 0.0f;
        chassis.motor_chassis[i].give_current = 0;//初始化时清零

        PID_init(&chassis.motor_speed_pid[i], PID_POSITION,
                 speed_pid,CHASSIS_SPEED_MAX_OUT,CHASSIS_SPEED_MAX_IOUT);
    }

    PID_init(&chassis.chassis_follow_pid, PID_POSITION,
             follow_pid, CHASSIS_FOLLOW_MAX_OUT,CHASSIS_FOLLOW_MAX_IOUT);
}

static void chassis_update_mode(void)
{
    chassis_mode_e mode = robot_get_mode(chassis.chassis_RC);
    int i;

    if (mode == chassis.chassis_mode)//如果当前模式未变化
        return;//不做变化

    chassis.chassis_mode = mode;//如果模式变化则更新当前模式存档

    for (i = 0; i < 4; i++)
        PID_clear(&chassis.motor_speed_pid[i]);

    PID_clear(&chassis.chassis_follow_pid);//模式变化后清理pid防止残留pid突跃
    
    if(mode == ROBOT_MODE_SPIN)
    {
        spin_phase_rad = 0.0f;
        spin_last_tick = HAL_GetTick();
    }
}

/* 把炮台坐标系下的速度旋转到底盘坐标系 */
static void chassis_rotate_input(fp32 *vx, fp32 *vy)//fp32 *为指针变量
{
    fp32 theta = gimbal_rel_angle_deg * CHASSIS_REL_SIGN * CHASSIS_DEG2RAD;//云台相对角*正负*角度弧度转换
    fp32 x = *vx;
    fp32 y = *vy;

    *vx = + x * cosf(theta) + y * sinf(theta);
    *vy = - x * sinf(theta) + y * cosf(theta);
}

/* 四轮麦轮逆解 */
static void chassis_apply_velocity(fp32 vx, fp32 vy, fp32 wz)
{
    const fp32 s = CHASSIS_SQRT2_HALF;
    const fp32 k = CHASSIS_WZ_GAIN;

    chassis.motor_chassis[0].speed_set = -vx * s - vy * s + wz * k;
    chassis.motor_chassis[1].speed_set = +vx * s - vy * s + wz * k;
    chassis.motor_chassis[2].speed_set = +vx * s + vy * s + wz * k;
    chassis.motor_chassis[3].speed_set = -vx * s + vy * s + wz * k;
	//普通/底盘跟随模式运动解算
}

static void chassis_set_control(void)
{
    const volatile RC_ctrl_t *rc = chassis.chassis_RC;
    fp32 vx = 0.0f;
    fp32 vy = 0.0f;
    fp32 wz = 0.0f;

    if (rc == NULL)
    {
        chassis.vx = chassis.vy = chassis.wz = 0.0f;
        chassis_apply_velocity(0.0f, 0.0f, 0.0f);
        return;
    }

    if (chassis.chassis_mode != ROBOT_MODE_OFF)//如果整机不处于急停模式
    {
        vx = rc_deadband(rc->rc.ch[3]) * CHASSIS_VX_GAIN * CHASSIS_VX_SIGN;
        vy = rc_deadband(rc->rc.ch[2]) * CHASSIS_VX_GAIN * CHASSIS_VY_SIGN;
    }//就正常接受遥控器信号

    switch (chassis.chassis_mode)
    {
        case ROBOT_MODE_OFF:
            vx = 0.0f;
            vy = 0.0f;
            wz = 0.0f;
            PID_clear(&chassis.chassis_follow_pid);//如果急停就清理pid
            break;

        case ROBOT_MODE_NORMAL:
			
            /* 左摇杆底盘平移，右摇杆只控云台 */
            break;

        case ROBOT_MODE_CHASSIS_TURN:
            /* 左摇杆底盘平移，右摇杆水平转底盘 */
            wz = rc_deadband(rc->rc.ch[0]) * CHASSIS_TURN_GAIN;
            break;

        case ROBOT_MODE_FOLLOW://跟随模式
			{
				fp32 err = -gimbal_rel_angle_deg * CHASSIS_FOLLOW_SIGN;
            	/* 平移沿炮口方向 */
            	chassis_rotate_input(&vx, &vy);

            	if (fabsf(err) > CHASSIS_FOLLOW_DEADBAND)
					{
						wz = CHASSIS_FOLLOW_SIGN * PID_calc(&chassis.chassis_follow_pid, gimbal_rel_angle_deg, 0.0f);//跟随模式外环
					}
            	else
            	{
                	PID_clear(&chassis.chassis_follow_pid);
                	wz = 0.0f;
            	}//如果误差大于死区就正常补偿，如果小于死区就使得输出为0
            	break;
			}
        case ROBOT_MODE_SPIN://小陀螺
			{
                uint32_t now_tick = HAL_GetTick();
                fp32 d = (now_tick - spin_last_tick) *0.001f;
                spin_last_tick = now_tick;
                spin_phase_rad += 2 * PAI * CHASSIS_SPIN_F * d;
                if(spin_phase_rad >= 2 * PAI)
                {
                    spin_phase_rad -= 2 * PAI;
                }					
                
				chassis_rotate_input(&vx,&vy);
                wz = CHASSIS_SPIN_BASE_SPEED + CHASSIS_SPIN_A * sinf(spin_phase_rad);
				break;
			}
				          
        default:
            break;
    }

    chassis.vx = vx;
    chassis.vy = vy;
    chassis.wz = wz;
    chassis_apply_velocity(vx, vy, wz);
}

static void chassis_control_loop(void)//内环（速度环）
{
    int i;

    for (i = 0; i < 4; i++)
    {
        fp32 speed = chassis.motor_chassis[i].chassis_motor_measure->speed_rpm *
                     3.1415926f * 19.0f * 2.0f / 60.0f;//pid反馈量

        chassis.motor_chassis[i].speed = speed;//更新当前速度值

        if (chassis.chassis_mode == ROBOT_MODE_OFF ||
            (fabsf(speed) < CHASSIS_STOP_DEADBAND &&
             fabsf(chassis.motor_chassis[i].speed_set) < CHASSIS_STOP_DEADBAND))//在满足急停模式和速度小于设定值二者任意一条时为单个轮子断电
        {
            PID_clear(&chassis.motor_speed_pid[i]);
            chassis.motor_chassis[i].give_current = 0;//清理pid
        }
//			else if (chassis.chassis_mode == ROBOT_MODE_SPIN)
//				{
//					
//				}
        else
        {
            chassis.motor_chassis[i].give_current =
                (int16_t)PID_calc(&chassis.motor_speed_pid[i],
                                  chassis.motor_chassis[i].speed,
                                  chassis.motor_chassis[i].speed_set);
        }
    }

    if (chassis.chassis_mode == ROBOT_MODE_OFF)
    {
        CAN_cmd_chassis_motor(0, 0, 0, 0);//急停模式下强制输出0电流
    }
    else
    {
        CAN_cmd_chassis_motor(chassis.motor_chassis[0].give_current,
                              chassis.motor_chassis[1].give_current,
                              chassis.motor_chassis[2].give_current,
                              chassis.motor_chassis[3].give_current);//非急停则正常输出电流
    }
}

void motor_task(void const *argument)
{
    (void)argument;

    chassis_init();//初始化

    while (1)
    {
        chassis.chassis_RC = get_remote_control_point();
        if(!remote_control_allow())
        {
            chassis.chassis_mode = ROBOT_MODE_OFF;
            chassis_set_control();
            chassis_control_loop();
        }
        else
        {
            chassis_update_mode();
            chassis_set_control();
            chassis_control_loop();
        }
        

        vTaskDelay(1);
    }
}

chassis_mode_e get_chassis_mode(void)
{
    return chassis.chassis_mode;
}

const chassis_move_t *get_chassis_point(void)
{
    return &chassis;
}
