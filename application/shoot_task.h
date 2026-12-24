#ifndef SHOOT_TASK_H
#define SHOOT_TASK_H

#include "main.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "struct_typedef.h"
#include "pid.h"
#include "CAN_receive.h"


#define SHOOT_SWITCH_CH        4
#define SHOOT_SW_UP_TH         300
#define SHOOT_SW_DOWN_TH      (-300)

//摩擦轮参数
#define FRIC_TARGET_RPM        10000.0f
#define FRIC_SPEED_KP          200.0f
#define FRIC_SPEED_KI          0.8f
#define FRIC_SPEED_KD          0.0f
#define FRIC_MAX_OUT           10000.0f
#define FRIC_MAX_IOUT          20.0f
#define FRIC_DIR_L             (-1.0f)   //左摩擦轮方向
#define FRIC_DIR_R             (+1.0f)   //右摩擦轮方向

/* 停止时主动刹车 */
#define FRIC_BRAKE_KP          3.0f    //刹车电流 = -KP * 当前转速
#define FRIC_BRAKE_MAX_OUT     4000.0f //刹车电流上限
#define FRIC_BRAKE_STOP_RPM    150.0f  //低于此转速彻底断电


//拨弹盘参数
#define TRIGGER_FREQ_HZ        5.0f      //目标拨弹频率:1 发/秒
#define TRIGGER_BULLET_PER_REV 9.0f     //拨弹盘转一圈拨几发
#define TRIGGER_REDUCTION      36.0f     //减速比
#define TRIGGER_ECD_PER_REV    8192.0f    //编码器每圈计数（2006 也是 8192）
#define TRIGGER_STEP_MS        (1000.0f / TRIGGER_FREQ_HZ)  //每两发之间的间隔
#define TRIGGER_ECD_PER_BULLET ((360.0f / TRIGGER_BULLET_PER_REV) / 360.0f * TRIGGER_REDUCTION * TRIGGER_ECD_PER_REV)
#define TRIGGER_POS_KP         0.03f
#define TRIGGER_MAX_RPM        5000.0f 
#define TRIGGER_POS_DIR        (+1.0f)    //方向
#define TRIGGER_FAULT_ECD      (3.0f * TRIGGER_ECD_PER_BULLET)  //误差超过三发认为方向反/失控
#define TRIGGER_FAULT_RPM      100.0f   //低于此转速且误差超限才判卡死
#define TRIGGER_TARGET_RPM  (60.0f * TRIGGER_REDUCTION * TRIGGER_FREQ_HZ / TRIGGER_BULLET_PER_REV)
#define TRIGGER_SPEED_KP       8000.0f
#define TRIGGER_SPEED_KI       0.0f
#define TRIGGER_SPEED_KD       0.0f
#define TRIGGER_MAX_OUT        10000.0f
#define TRIGGER_MAX_IOUT       0.0f
#define TRIGGER_DIR            (+1.0f)  //拨弹方向
#define FRIC_JUDGE_WAIT       0.8f      // 判断到多少速度比例时启动

void shoot_task(void const *argument);

#endif
