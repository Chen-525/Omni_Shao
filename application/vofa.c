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

void vofa_task(void const *argument)
{
    TickType_t wake;
    const volatile IMU_HIPNUC_data_t *imu = get_IMU_HIPNUC_data_point();
    uint32_t frame;
    float data[7];
    (void)argument;
    MX_USART1_UART_Init();  /* PA9 TX, 115200 8N1 */
    wake = xTaskGetTickCount();

    for (;;)
    {
        /* Retry if the TIM4 ISR updated the IMU during the snapshot. */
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
            data[3] = imu->gyro[0] * VOFA_RAD_TO_DEG;  /* X, deg/s */
            data[4] = imu->gyro[1] * VOFA_RAD_TO_DEG;  /* Y, deg/s */
            data[5] = imu->gyro[2] * VOFA_RAD_TO_DEG;  /* Z, deg/s */
        } while (frame != imu->frame_cnt);
        data[6] = (float)(frame % 1000U); /* valid IMU frames, wraps at 1000 */

        vofa_justfloat_output(data, sizeof(data) / sizeof(data[0]), &huart1);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(VOFA_PERIOD_MS));
    }
}
