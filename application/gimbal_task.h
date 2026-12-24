/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       gimbal_task.c/h
  * @brief      gimbal control task, because use the euler angle calculated by
  *             gyro sensor, range (-pi,pi), angle set-point must be in this 
  *             range.gimbal has two control mode, gyro mode and enconde mode
  *             gyro mode: use euler angle to control, encond mode: use enconde
  *             angle to control. and has some special mode:cali mode, motionless
  *             mode.
  *             锟斤拷锟斤拷锟教拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟教ㄊ癸拷锟斤拷锟斤拷锟斤拷墙锟斤拷锟斤拷锟侥角度ｏ拷锟戒范围锟节ｏ拷-pi,pi锟斤拷
  *             锟绞讹拷锟斤拷锟斤拷目锟斤拷嵌染锟轿拷锟轿э拷锟斤拷锟斤拷锟斤拷锟斤拷锟皆角度硷拷锟斤拷暮锟斤拷锟斤拷锟斤拷锟教拷锟揭拷锟轿?锟斤拷
  *             状态锟斤拷锟斤拷锟斤拷锟角匡拷锟斤拷状态锟斤拷锟斤拷锟矫帮拷锟斤拷锟斤拷锟斤拷锟角斤拷锟斤拷锟斤拷锟教拷墙锟斤拷锌锟斤拷疲锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟?  *             状态锟斤拷通锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷谋锟斤拷锟街碉拷锟斤拷频锟叫Ｗ硷拷锟斤拷锟斤拷饣癸拷锟叫Ｗ甲刺拷锟酵Ｖ棺刺拷取锟?  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.1.0     Nov-11-2019     RM              1. add some annotation
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */
	

#ifndef GIMBAL_TASK_H
#define GIMBAL_TASK_H
#include "struct_typedef.h"
#include "CAN_receive.h"
#include "pid.h"
#include "remote_control.h"
#include "chassis_task.h"
#include "kalman.h"

//pitch speed close-loop PID params, max out and max iout
//pitch 锟劫度伙拷 PID锟斤拷锟斤拷锟皆硷拷 PID锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟?
#define PITCH_SPEED_PID_KP        2900.0f
#define PITCH_SPEED_PID_KI        60.0f
#define PITCH_SPEED_PID_KD        0.0f
#define PITCH_SPEED_PID_MAX_OUT   30000.0f
#define PITCH_SPEED_PID_MAX_IOUT  10000.0f

//yaw speed close-loop PID params, max out and max iout
//yaw 锟劫度伙拷 PID锟斤拷锟斤拷锟皆硷拷 PID锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟?
#define YAW_SPEED_PID_KP        3600.0f
#define YAW_SPEED_PID_KI        20.0f
#define YAW_SPEED_PID_KD        0.0f
#define YAW_SPEED_PID_MAX_OUT   30000.0f
#define YAW_SPEED_PID_MAX_IOUT  5000.0f

//pitch gyro angle close-loop PID params, max out and max iout
//pitch 锟角度伙拷 锟角讹拷锟斤拷锟斤拷锟斤拷锟角斤拷锟斤拷 PID锟斤拷锟斤拷锟皆硷拷 PID锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟?
#define PITCH_GYRO_ABSOLUTE_PID_KP 15.0f
#define PITCH_GYRO_ABSOLUTE_PID_KI 0.0f
#define PITCH_GYRO_ABSOLUTE_PID_KD 0.0f

#define PITCH_GYRO_ABSOLUTE_PID_MAX_OUT 10.0f
#define PITCH_GYRO_ABSOLUTE_PID_MAX_IOUT 0.0f

//yaw gyro angle close-loop PID params, max out and max iout
//yaw 锟角度伙拷 锟角讹拷锟斤拷锟斤拷锟斤拷锟角斤拷锟斤拷 PID锟斤拷锟斤拷锟皆硷拷 PID锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟?
#define YAW_GYRO_ABSOLUTE_PID_KP        26.0f
#define YAW_GYRO_ABSOLUTE_PID_KI        0.0f
#define YAW_GYRO_ABSOLUTE_PID_KD        0.3f
#define YAW_GYRO_ABSOLUTE_PID_MAX_OUT   10.0f
#define YAW_GYRO_ABSOLUTE_PID_MAX_IOUT  0.0f

//pitch encode angle close-loop PID params, max out and max iout
//pitch 锟角度伙拷 锟角讹拷锟缴憋拷锟斤拷锟斤拷 PID锟斤拷锟斤拷锟皆硷拷 PID锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟?
#define PITCH_ENCODE_RELATIVE_PID_KP 15.0f
#define PITCH_ENCODE_RELATIVE_PID_KI 0.00f
#define PITCH_ENCODE_RELATIVE_PID_KD 0.0f

#define PITCH_ENCODE_RELATIVE_PID_MAX_OUT 10.0f
#define PITCH_ENCODE_RELATIVE_PID_MAX_IOUT 0.0f

//yaw encode angle close-loop PID params, max out and max iout
//yaw 锟角度伙拷 锟角讹拷锟缴憋拷锟斤拷锟斤拷 PID锟斤拷锟斤拷锟皆硷拷 PID锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟?
#define YAW_ENCODE_RELATIVE_PID_KP        8.0f
#define YAW_ENCODE_RELATIVE_PID_KI        0.0f
#define YAW_ENCODE_RELATIVE_PID_KD        0.0f
#define YAW_ENCODE_RELATIVE_PID_MAX_OUT   10.0f
#define YAW_ENCODE_RELATIVE_PID_MAX_IOUT  0.0f


//锟斤拷锟斤拷锟绞硷拷锟?锟斤拷锟斤拷一锟斤拷时锟斤拷
#define GIMBAL_TASK_INIT_TIME 201
//yaw,pitch锟斤拷锟斤拷通锟斤拷锟皆硷拷状态锟斤拷锟斤拷通锟斤拷
#define YAW_CHANNEL   2
#define PITCH_CHANNEL 3
#define GIMBAL_MODE_CHANNEL 0

//turn 180锟斤拷
//锟斤拷头180 锟斤拷锟斤拷
#define TURN_KEYBOARD KEY_PRESSED_OFFSET_F
//turn speed
//锟斤拷头锟斤拷台锟劫讹拷
#define TURN_SPEED    0.04f
//锟斤拷锟皆帮拷锟斤拷锟斤拷未使锟斤拷
#define TEST_KEYBOARD KEY_PRESSED_OFFSET_R
//rocker value deadband
//遥锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷为遥锟斤拷锟斤拷锟斤拷锟节诧拷锟届，摇锟斤拷锟斤拷锟叫间，锟斤拷值锟斤拷一锟斤拷为锟斤拷
#define RC_DEADBAND   10


#define YAW_RC_SEN    -0.000005f
#define PITCH_RC_SEN  -0.000006f //0.005

#define YAW_MOUSE_SEN   0.00005f
#define PITCH_MOUSE_SEN 0.00015f

#define YAW_ENCODE_SEN    0.01f
#define PITCH_ENCODE_SEN  0.01f

#define GIMBAL_CONTROL_TIME 1

//test mode, 0 close, 1 open
//锟斤拷台锟斤拷锟斤拷模式 锟疥定锟斤拷 0 为锟斤拷使锟矫诧拷锟斤拷模式
#define GIMBAL_TEST_MODE 0

#define PITCH_TURN  1
#define YAW_TURN    0

//锟斤拷锟斤拷锟斤拷锟街碉拷锟斤拷锟皆硷拷锟斤拷值
#define HALF_ECD_RANGE  4096
#define ECD_RANGE       8191
//锟斤拷台锟斤拷始锟斤拷锟斤拷锟斤拷值锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟?锟斤拷锟斤拷锟斤拷锟斤拷罘段э拷锟酵Ｖ挂伙拷锟绞憋拷锟斤拷约锟斤拷锟斤拷时锟斤拷6s锟斤拷锟斤拷锟斤拷始锟斤拷状态锟斤拷
#define GIMBAL_INIT_ANGLE_ERROR     0.1f
#define GIMBAL_INIT_STOP_TIME       100
#define GIMBAL_INIT_TIME            6000
#define GIMBAL_CALI_REDUNDANT_ANGLE 0.1f
//锟斤拷台锟斤拷始锟斤拷锟斤拷锟斤拷值锟斤拷锟劫讹拷锟皆硷拷锟斤拷锟狡碉拷锟侥角讹拷
#define GIMBAL_INIT_PITCH_SPEED     0.004f
#define GIMBAL_INIT_YAW_SPEED       0.005f

#define INIT_YAW_SET    0.0f
#define INIT_PITCH_SET  0.0f

//锟斤拷台校准锟斤拷值锟斤拷时锟津，凤拷锟斤拷原始锟斤拷锟斤拷值锟斤拷锟皆硷拷锟斤拷转时锟戒，通锟斤拷锟斤拷锟斤拷锟斤拷锟叫断讹拷转
#define GIMBAL_CALI_MOTOR_SET   8000
#define GIMBAL_CALI_STEP_TIME   2000
#define GIMBAL_CALI_GYRO_LIMIT  0.1f

#define GIMBAL_CALI_PITCH_MAX_STEP  1
#define GIMBAL_CALI_PITCH_MIN_STEP  2
#define GIMBAL_CALI_YAW_MAX_STEP    3
#define GIMBAL_CALI_YAW_MIN_STEP    4

#define GIMBAL_CALI_START_STEP  GIMBAL_CALI_PITCH_MAX_STEP
#define GIMBAL_CALI_END_STEP    5

//锟叫讹拷遥锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟绞憋拷锟斤拷约锟揭ｏ拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷卸希锟斤拷锟斤拷锟斤拷锟教▂aw锟斤拷锟斤拷值锟皆凤拷锟斤拷锟斤拷锟斤拷漂锟斤拷
#define GIMBAL_MOTIONLESS_RC_DEADLINE 10
#define GIMBAL_MOTIONLESS_TIME_MAX    3000

//锟斤拷锟斤拷锟斤拷锟街底拷锟斤拷山嵌锟街?
#ifndef MOTOR_ECD_TO_RAD
#define MOTOR_ECD_TO_RAD 0.000766990394f //      2*  PI  /8192
#endif


void gimbal_yaw_task();


typedef enum
{
    GIMBAL_MOTOR_RAW = 0, //原始数据
    GIMBAL_MOTOR_GYRO,    //陀螺仪
    GIMBAL_MOTOR_ENCONDE, //编码器
} gimbal_motor_mode_e;

typedef struct
{
    fp32 kp;
    fp32 ki;
    fp32 kd;

    fp32 set;
    fp32 get;
    fp32 err;

    fp32 max_out;
    fp32 max_iout;

    fp32 Pout;
    fp32 Iout;
    fp32 Dout;

    fp32 out;
} gimbal_PID_t;



typedef struct
{
    
    gimbal_PID_t gimbal_motor_absolute_angle_pid;
    gimbal_PID_t gimbal_motor_relative_angle_pid;
    pid_type_def gimbal_motor_gyro_pid;
    gimbal_motor_mode_e gimbal_motor_mode;
    gimbal_motor_mode_e last_gimbal_motor_mode;
    uint16_t offset_ecd;
    fp32 max_relative_angle; //rad
    fp32 min_relative_angle; //rad

    fp32 relative_angle;     //rad
    fp32 relative_angle_set; //rad
    fp32 absolute_angle;     //rad
    fp32 absolute_angle_set; //rad
    fp32 motor_gyro;         //rad/s
    fp32 motor_gyro_set;
    fp32 motor_speed;
    fp32 raw_cmd_current;
    fp32 current_set;
	
	
	
    int16_t given_current;
    
//自瞄
	uint8_t aimbot_mode;
    fp32 aimbot_target_yaw;
    fp32 aimbot_target_pitch;

Kalman1D_TypeDef yaw_kalman;
//培训设置：	
	const volatile RC_ctrl_t *chassis_RC;
	
	pid_type_def gimbal_pitch_angle_pid ;
	pid_type_def gimbal_pitch_speed_pid ;
	pid_type_def gimbal_yaw_angle_pid;
	pid_type_def gimbal_yaw_speed_pid;
	pid_type_def world_follow_angle_pid;
	pid_type_def world_follow_speed_pid;
	pid_type_def world_spin_angle_pid;
	pid_type_def world_spin_speed_pid;
	pid_type_def gimbal_text_pid;
	
	
	fp32 gimbal_yaw_angle;
	fp32 gimbal_yaw_speed;
	fp32 gimbal_yaw_ecd;
	
	fp32 gimbal_yaw_speed_set;
	fp32 world_follow_speed_set;
	fp32 world_spin_speed_set;
	fp32 gimbal_text_ecd_set;
	
	fp32 target_angle;//YAW用
	fp32 target_ecd;//PITCH用
	
	fp32 given_yaw_current;
	fp32 given_world_follow_current;
	fp32 given_world_spin_current;
	fp32 given_text_current;
	
	
	fp32 ref_pitch_angle;
	fp32 set_pitch_angle;
	fp32 ref_pitch_speed;
	fp32 set_pitch_speed;
	fp32 given_pitch_current;
	
	

	fp32 ref_angle;
	fp32 set_angle;
	fp32 zero_angle;
    chassis_mode_e gimbal_mode;
	const motor_measure_t *gimbal_yaw_measure;
	const motor_measure_t *gimbal_pitch_measure;

	
} gimbal_motor_t;






typedef struct
{
    fp32 max_yaw;
    fp32 min_yaw;
    fp32 max_pitch;
    fp32 min_pitch;
    uint16_t max_yaw_ecd;
    uint16_t min_yaw_ecd;
    uint16_t max_pitch_ecd;
    uint16_t min_pitch_ecd;
    uint8_t step;
} gimbal_step_cali_t;

typedef struct
{
    const volatile RC_ctrl_t *gimbal_rc_ctrl;
    const fp32 *gimbal_INT_angle_point;
    const fp32 *gimbal_INT_gyro_point;
    gimbal_motor_t gimbal_yaw_motor;
    gimbal_motor_t gimbal_pitch_motor;
    gimbal_step_cali_t gimbal_cali;
} gimbal_control_t;

/**
  * @brief          return yaw motor data point
  * @param[in]      none
  * @retval         yaw motor data point
  */
/**
  * @brief          锟斤拷锟斤拷yaw 锟斤拷锟斤拷锟斤拷锟街革拷锟?  * @param[in]      none
  * @retval         yaw锟斤拷锟街革拷锟?  */
extern const gimbal_motor_t *get_yaw_motor_point(void);

/**
  * @brief          return pitch motor data point
  * @param[in]      none
  * @retval         pitch motor data point
  */
/**
  * @brief          锟斤拷锟斤拷pitch 锟斤拷锟斤拷锟斤拷锟街革拷锟?  * @param[in]      none
  * @retval         pitch
  */
extern const gimbal_motor_t *get_pitch_motor_point(void);

/**
  * @brief          gimbal task, osDelay GIMBAL_CONTROL_TIME (1ms) 
  * @param[in]      pvParameters: null
  * @retval         none
  */
/**
  * @brief          锟斤拷台锟斤拷锟今，硷拷锟?GIMBAL_CONTROL_TIME 1ms
  * @param[in]      pvParameters: 锟斤拷
  * @retval         none
  */

extern void gimbal_task(void const *pvParameters);

/**
  * @brief          gimbal cali calculate, return motor offset encode, max and min relative angle
  * @param[out]     yaw_offse:yaw middle place encode
  * @param[out]     pitch_offset:pitch place encode
  * @param[out]     max_yaw:yaw max relative angle
  * @param[out]     min_yaw:yaw min relative angle
  * @param[out]     max_yaw:pitch max relative angle
  * @param[out]     min_yaw:pitch min relative angle
  * @retval         none
  */
/**
  * @brief          锟斤拷台校准锟斤拷锟姐，锟斤拷校准锟斤拷录锟斤拷锟斤拷值,锟斤拷锟?锟斤拷小值锟斤拷锟斤拷
  * @param[out]     yaw 锟斤拷值 指锟斤拷
  * @param[out]     pitch 锟斤拷值 指锟斤拷
  * @param[out]     yaw 锟斤拷锟斤拷锟皆角讹拷 指锟斤拷
  * @param[out]     yaw 锟斤拷小锟斤拷越嵌锟?指锟斤拷
  * @param[out]     pitch 锟斤拷锟斤拷锟皆角讹拷 指锟斤拷
  * @param[out]     pitch 锟斤拷小锟斤拷越嵌锟?指锟斤拷
  * @retval         锟斤拷锟斤拷1 锟斤拷锟斤拷锟缴癸拷校准锟斤拷希锟?锟斤拷锟斤拷0 锟斤拷锟斤拷未校准锟斤拷
  * @waring         锟斤拷锟斤拷锟斤拷锟绞癸拷玫锟絞imbal_control 锟斤拷态锟斤拷锟斤拷锟斤拷锟铰猴拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷通锟斤拷指锟诫复锟斤拷
  */
extern bool_t cmd_cali_gimbal_hook(uint16_t *yaw_offset, uint16_t *pitch_offset, fp32 *max_yaw, fp32 *min_yaw, fp32 *max_pitch, fp32 *min_pitch);

/**
  * @brief          gimbal cali data, set motor offset encode, max and min relative angle
  * @param[in]      yaw_offse:yaw middle place encode
  * @param[in]      pitch_offset:pitch place encode
  * @param[in]      max_yaw:yaw max relative angle
  * @param[in]      min_yaw:yaw min relative angle
  * @param[in]      max_yaw:pitch max relative angle
  * @param[in]      min_yaw:pitch min relative angle
  * @retval         none
  */
/**
  * @brief          锟斤拷台校准锟斤拷锟矫ｏ拷锟斤拷校准锟斤拷锟斤拷台锟斤拷值锟皆硷拷锟斤拷小锟斤拷锟斤拷械锟斤拷越嵌锟?  * @param[in]      yaw_offse:yaw 锟斤拷值
  * @param[in]      pitch_offset:pitch 锟斤拷值
  * @param[in]      max_yaw:max_yaw:yaw 锟斤拷锟斤拷锟皆角讹拷
  * @param[in]      min_yaw:yaw 锟斤拷小锟斤拷越嵌锟?  * @param[in]      max_yaw:pitch 锟斤拷锟斤拷锟皆角讹拷
  * @param[in]      min_yaw:pitch 锟斤拷小锟斤拷越嵌锟?  * @retval         锟斤拷锟截匡拷
  * @waring         锟斤拷锟斤拷锟斤拷锟绞癸拷玫锟絞imbal_control 锟斤拷态锟斤拷锟斤拷锟斤拷锟铰猴拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷通锟斤拷指锟诫复锟斤拷
  */
extern void set_cali_gimbal_hook(const uint16_t yaw_offset, const uint16_t pitch_offset, const fp32 max_yaw, const fp32 min_yaw, const fp32 max_pitch, const fp32 min_pitch);
#endif
