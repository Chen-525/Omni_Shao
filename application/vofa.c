/*
 * @Descripttion: 
 * @version: 
 * @Author: Chenfu
 * @Date: 2022-12-05 12:39:07
 * @LastEditTime: 2022-12-05 14:15:53
 */
#include "vofa.h"
#include "usart_receive.h"
#include "IMU_HIPNUC.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include "gimbal_task.h"

#define VOFA_PERIOD_MS 10U
#define VOFA_RAD_TO_DEG (1.0f / IMU_HIPNUC_DEG_TO_RAD)

/* Keil Watch: HAL_OK indicates local TX completion only. */
volatile uint32_t vofa_tx_ok;
volatile uint32_t vofa_tx_fail;
volatile int32_t vofa_tx_status = -1; /* -1 before first send */

void vofa_justfloat_output(const float *data, uint8_t num, UART_HandleTypeDef *huart)
{
    static const uint8_t tail[] = {0x00, 0x00, 0x80, 0x7F};
    uint8_t frame[num * sizeof(float) + sizeof(tail)];
    memcpy(frame, data, num * sizeof(float));
    memcpy(frame + num * sizeof(float), tail, sizeof(tail));
    vofa_tx_status = HAL_UART_Transmit(huart, frame, sizeof(frame), 100);
    if (vofa_tx_status == HAL_OK)
        ++vofa_tx_ok;
    else
        ++vofa_tx_fail;
}

/* CH7..20 为 Yaw 控制数据，CH21..22 为松杆制动观测数据。 */
static float yaw_data[16];
static uint8_t have_sample;

void vofa_yaw_sample(float actual, float target, float set, float rate,
                     float output, float stick, float mode, float feedback,
                     float gyro_z, float chassis_rate,
                     float release_active, float release_damp)
{
    yaw_data[0] = actual * VOFA_RAD_TO_DEG;
    yaw_data[1] = target * VOFA_RAD_TO_DEG;
    yaw_data[2] = set * VOFA_RAD_TO_DEG;
    yaw_data[3] = rate * VOFA_RAD_TO_DEG;
    yaw_data[4] = output;
    yaw_data[5] = stick;
    if (mode != yaw_data[6]) have_sample = 0;
    yaw_data[6] = mode;
    yaw_data[7] = feedback;
    if (!have_sample || output < yaw_data[8]) yaw_data[8] = output;
    if (!have_sample || output > yaw_data[9]) yaw_data[9] = output;
    yaw_data[10] = (float)(HAL_GetTick() % 1000000U);
    yaw_data[11] = chassis_rate * VOFA_RAD_TO_DEG;
    yaw_data[12] = gyro_z * VOFA_RAD_TO_DEG;
    yaw_data[13] = rate * VOFA_RAD_TO_DEG;
    yaw_data[14] = release_active;
    yaw_data[15] = release_damp;
    have_sample = 1;
}

extern void uart2_diag_poll(void);
void vofa_task(void const *argument)
{
    TickType_t wake;
    const volatile IMU_HIPNUC_data_t *imu = get_IMU_HIPNUC_data_point();
    const volatile gimbal_para_t *gimbal = get_gimbal_para_point();
    uint32_t frame;
    float data[23];
    (void)argument;
    MX_USART1_UART_Init();  /* UART2: PA9 TX / PB7 RX */
    wake = xTaskGetTickCount();

    for (;;)
    {
        uart2_diag_poll();
        /* 读取期间若 TIM7 更新了 IMU 数据，则重新取样。 */
        do
        {
            frame = imu->frame_cnt;
//            data[0] = imu->angle[0] * VOFA_RAD_TO_DEG; /* yaw, deg */
//            data[1] = imu->angle[1] * VOFA_RAD_TO_DEG; /* pitch, deg */
//            data[2] = imu->angle[2] * VOFA_RAD_TO_DEG; /* roll, deg */
//            data[3] = imu->gyro[0] * VOFA_RAD_TO_DEG;  /* X, deg/s */
//            data[4] = imu->gyro[1] * VOFA_RAD_TO_DEG;  /* Y, deg/s */
//            data[5] = imu->gyro[2] * VOFA_RAD_TO_DEG;  /* Z, deg/s */
            data[0] = imu->angle[0] * VOFA_RAD_TO_DEG; /* yaw, deg */
            data[1] = imu->angle[1] * VOFA_RAD_TO_DEG; /* pitch, deg */
            data[2] = imu->angle[2] * VOFA_RAD_TO_DEG; /* roll, deg */
            data[3] = gimbal->gimbal_yaw_motor.imu_accumulation;  /* X, deg/s */
            data[4] = gimbal->gimbal_yaw_motor.imu_angle_set;  /* Y, deg/s */
            data[5] = gimbal->gimbal_yaw_motor.angle_set;  /* Z, deg/s */
        } while (frame != imu->frame_cnt);
        data[6] = (float)(frame % 1000U); /* valid IMU frames, wraps at 1000 */

        /* The producer is the higher priority gimbal task. */
        taskENTER_CRITICAL();
        memcpy(&data[7], yaw_data, sizeof(yaw_data));
        have_sample = 0;
        taskEXIT_CRITICAL();
        vofa_justfloat_output(data, sizeof(data) / sizeof(data[0]), &huart1);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(VOFA_PERIOD_MS));
    }
}
