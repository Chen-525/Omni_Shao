/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       detect_task.c/h
  * @brief      detect error task, judged by receiving data time. provide detect
                hook function, error exist function.
  *             锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷 通锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷时锟斤拷锟斤拷锟叫讹拷.锟结供 锟斤拷夤筹拷雍锟斤拷锟?锟斤拷锟斤拷锟斤拷诤锟斤拷锟?
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.1.0     Nov-11-2019     RM              1. add oled, gyro accel and mag sensors
  *
  @verbatim
  ==============================================================================
    add a sensor 
    1. in detect_task.h, add the sensor name at the end of errorList,like
    enum errorList
    {
        ...
        XXX_TOE,    //new sensor
        ERROR_LIST_LENGHT,
    };
    2.in detect_init function, add the offlineTime, onlinetime, priority params,like
        uint16_t set_item[ERROR_LIST_LENGHT][3] =
        {
            ...
            {n,n,n}, //XX_TOE
        };
    3. if XXX_TOE has data_is_error_fun ,solve_lost_fun,solve_data_error_fun function, 
        please assign to function pointer.
    4. when XXX_TOE sensor data come, add the function detect_hook(XXX_TOE) function.
    锟斤拷锟揭拷锟斤拷锟揭伙拷锟斤拷锟斤拷璞?    1.锟斤拷一锟斤拷锟斤拷detect_task.h锟斤拷锟斤拷锟斤拷锟借备锟斤拷锟斤拷锟斤拷errorList锟斤拷锟斤拷锟斤拷锟?    enum errorList
    {
        ...
        XXX_TOE,    //锟斤拷锟借备
        ERROR_LIST_LENGHT,
    };
    2.锟斤拷detect_init锟斤拷锟斤拷,锟斤拷锟斤拷offlineTime, onlinetime, priority锟斤拷锟斤拷
        uint16_t set_item[ERROR_LIST_LENGHT][3] =
        {
            ...
            {n,n,n}, //XX_TOE
        };
    3.锟斤拷锟斤拷锟絛ata_is_error_fun ,solve_lost_fun,solve_data_error_fun锟斤拷锟斤拷锟斤拷锟斤拷值锟斤拷锟斤拷锟斤拷指锟斤拷
    4.锟斤拷XXX_TOE锟借备锟斤拷锟斤拷锟斤拷锟斤拷时锟斤拷, 锟斤拷锟接猴拷锟斤拷detect_hook(XXX_TOE).
  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */
  
#include "detect_task.h"
#include "cmsis_os.h"
#include "remote_control.h"


/**
  * @brief          init error_list, assign  offline_time, online_time, priority.
  * @param[in]      time: system time
  * @retval         none
  */
/**
  * @brief          锟斤拷始锟斤拷error_list,锟斤拷值 offline_time, online_time, priority
  * @param[in]      time:系统时锟斤拷
  * @retval         none
  */
static void detect_init(uint32_t time);




error_t error_list[ERROR_LIST_LENGHT + 1];


#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t detect_task_stack;
#endif


/**
  * @brief          detect task
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
/**
  * @brief          锟斤拷锟斤拷锟斤拷锟?  * @param[in]      pvParameters: NULL
  * @retval         none
  */
void detect_task(void const *pvParameters)
{
    static uint32_t system_time;
    system_time = xTaskGetTickCount();
    //init,锟斤拷始锟斤拷
    detect_init(system_time);
    //wait a time.锟斤拷锟斤拷一锟斤拷时锟斤拷
    vTaskDelay(DETECT_TASK_INIT_TIME);

    while (1)
    {
        static uint8_t error_num_display = 0;
        system_time = xTaskGetTickCount();

        error_num_display = ERROR_LIST_LENGHT;
        error_list[ERROR_LIST_LENGHT].is_lost = 0;
        error_list[ERROR_LIST_LENGHT].error_exist = 0;

        for (int i = 0; i < ERROR_LIST_LENGHT; i++)
        {
            //disable, continue
            //未使锟杰ｏ拷锟斤拷锟斤拷
            if (error_list[i].enable == 0)
            {
                continue;
            }

            //judge offline.锟叫断碉拷锟斤拷
            if (system_time - error_list[i].new_time > error_list[i].set_offline_time)
            {
                if (error_list[i].error_exist == 0)
                {
                    //record error and time
                    //锟斤拷录锟斤拷锟斤拷锟皆硷拷锟斤拷锟斤拷时锟斤拷
                    error_list[i].is_lost = 1;
                    error_list[i].error_exist = 1;
                    error_list[i].lost_time = system_time;
                }
                //judge the priority,save the highest priority ,
                //锟叫断达拷锟斤拷锟斤拷锟饺硷拷锟斤拷 锟斤拷锟斤拷锟斤拷锟饺硷拷锟斤拷叩拇锟斤拷锟斤拷锟?
    if (error_list[i].priority > error_list[error_num_display].priority)
                {
                    error_num_display = i;
                }
                

                error_list[ERROR_LIST_LENGHT].is_lost = 1;
                error_list[ERROR_LIST_LENGHT].error_exist = 1;
                //if solve_lost_fun != NULL, run it
                //锟斤拷锟斤拷峁╋拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟叫斤拷锟斤拷锟斤拷锟?
    if (error_list[i].solve_lost_fun != NULL)
                {
                    error_list[i].solve_lost_fun();
                }
            }
            else if (system_time - error_list[i].work_time < error_list[i].set_online_time)
            {
                //just online, maybe unstable, only record
                //锟秸革拷锟斤拷锟竭ｏ拷锟斤拷锟杰达拷锟斤拷锟斤拷锟捷诧拷锟饺讹拷锟斤拷只锟斤拷录锟斤拷锟斤拷失锟斤拷
                error_list[i].is_lost = 0;
                error_list[i].error_exist = 1;
            }
            else
            {
                error_list[i].is_lost = 0;
                //锟叫讹拷锟角凤拷锟斤拷锟斤拷锟斤拷荽锟斤拷锟?                //judge if exist data error
                if (error_list[i].data_is_error != NULL)
                {
                    error_list[i].error_exist = 1;
                }
                else
                {
                    error_list[i].error_exist = 0;
                }
                //calc frequency
                //锟斤拷锟斤拷频锟斤拷
                if (error_list[i].new_time > error_list[i].last_time)
                {
                    error_list[i].frequency = configTICK_RATE_HZ / (fp32)(error_list[i].new_time - error_list[i].last_time);
                }
            }
        }

        vTaskDelay(DETECT_CONTROL_TIME);
#if INCLUDE_uxTaskGetStackHighWaterMark
        detect_task_stack = uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}


/**
  * @brief          get toe error status
  * @param[in]      toe: table of equipment
  * @retval         true (eror) or false (no error)
  */
/**
  * @brief          锟斤拷取锟借备锟斤拷应锟侥达拷锟斤拷状态
  * @param[in]      toe:锟借备目录
  * @retval         true(锟斤拷锟斤拷) 锟斤拷锟斤拷false(没锟斤拷锟斤拷)
  */
bool_t toe_is_error(uint8_t toe)
{
    return (error_list[toe].error_exist == 1);
}

/**
  * @brief          record the time
  * @param[in]      toe: table of equipment
  * @retval         none
  */
/**
  * @brief          锟斤拷录时锟斤拷
  * @param[in]      toe:锟借备目录
  * @retval         none
  */
void detect_hook(uint8_t toe)
{
    error_list[toe].last_time = error_list[toe].new_time;
    error_list[toe].new_time = xTaskGetTickCount();
    
    if (error_list[toe].is_lost)
    {
        error_list[toe].is_lost = 0;
        error_list[toe].work_time = error_list[toe].new_time;
    }
    
    if (error_list[toe].data_is_error_fun != NULL)
    {
        if (error_list[toe].data_is_error_fun())
        {
            error_list[toe].error_exist = 1;
            error_list[toe].data_is_error = 1;

            if (error_list[toe].solve_data_error_fun != NULL)
            {
                error_list[toe].solve_data_error_fun();
            }
        }
        else
        {
            error_list[toe].data_is_error = 0;
        }
    }
    else
    {
        error_list[toe].data_is_error = 0;
    }
}

/**
  * @brief          get error list
  * @param[in]      none
  * @retval         the point of error_list
  */
/**
  * @brief          锟矫碉拷锟斤拷锟斤拷锟叫憋拷
  * @param[in]      none
  * @retval         error_list锟斤拷指锟斤拷
  */
const error_t *get_error_list_point(void)
{
    return error_list;
}

extern void OLED_com_reset(void);
static void detect_init(uint32_t time)
{
    //锟斤拷锟斤拷锟斤拷锟斤拷时锟戒，锟斤拷锟斤拷锟饺讹拷锟斤拷锟斤拷时锟戒，锟斤拷锟饺硷拷 offlineTime onlinetime priority
    uint16_t set_item[ERROR_LIST_LENGHT][3] =
        {
            {200, 40, 15},   //SBUS
            {10, 10, 11},   //motor1
            {10, 10, 10},   //motor2
            {10, 10, 9},    //motor3
            {10, 10, 8},    //motor4
            {2, 3, 14},     //yaw
            {2, 3, 13},     //pitch
            {10, 10, 12},   //trigger
            {2, 3, 7},      //board gyro
            {5, 5, 7},      //board accel
            {40, 200, 7},   //board mag
            {100, 100, 5},  //referee
            {10, 10, 7},    //rm imu
            {100, 100, 1},  //oled
        };

    for (uint8_t i = 0; i < ERROR_LIST_LENGHT; i++)
    {
        error_list[i].set_offline_time = set_item[i][0];
        error_list[i].set_online_time = set_item[i][1];
        error_list[i].priority = set_item[i][2];
        error_list[i].data_is_error_fun = NULL;
        error_list[i].solve_lost_fun = NULL;
        error_list[i].solve_data_error_fun = NULL;

        error_list[i].enable = 1;
        error_list[i].error_exist = 1;
        error_list[i].is_lost = 1;
        error_list[i].data_is_error = 1;
        error_list[i].frequency = 0.0f;
        error_list[i].new_time = time;
        error_list[i].last_time = time;
        error_list[i].lost_time = time;
        error_list[i].work_time = time;
    }


    error_list[DBUS_TOE].data_is_error_fun = RC_data_is_error;
    error_list[DBUS_TOE].solve_lost_fun = slove_RC_lost;
    error_list[DBUS_TOE].solve_data_error_fun = slove_data_error;

}
