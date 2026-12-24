#ifndef __CHASSIS_TASK_H
#define __CHASSIS_TASK_H

#include "struct_typedef.h"
#include "main.h"
#include "cmsis_os.h"
#include "pid.h"
#include "CAN_receive.h"
#include "remote_control.h"


 
typedef enum
{
    ROBOT_MODE_OFF = 0,
    ROBOT_MODE_NORMAL,
    ROBOT_MODE_CHASSIS_TURN,
    ROBOT_MODE_FOLLOW,
    ROBOT_MODE_SPIN
} chassis_mode_e;

typedef struct
{
    const motor_measure_t *chassis_motor_measure;
    fp32 speed;
    fp32 speed_set;
    int16_t give_current;
} chassis_motor_t;



typedef struct
{
    const volatile RC_ctrl_t *chassis_RC;
    chassis_mode_e chassis_mode;

    chassis_motor_t motor_chassis[4];
    pid_type_def motor_speed_pid[4];
    pid_type_def chassis_follow_pid;

    fp32 vx;
    fp32 vy;
    fp32 wz;
} chassis_move_t;



void motor_task(void const *argument);

chassis_mode_e robot_get_mode(const volatile RC_ctrl_t *rc);
chassis_mode_e get_chassis_mode(void);
const chassis_move_t *get_chassis_point(void);

#endif
