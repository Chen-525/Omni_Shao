/*
 * @Descripttion: 
 * @version: 
 * @Author: Chenfu
 * @Date: 2022-12-05 12:39:18
 * @LastEditTime: 2022-12-05 13:37:36
 */
#ifndef VOFA_H
#define VOFA_H
#include <stdint.h>
#include "usart.h"

void vofa_task(void const *argument);
void vofa_justfloat_output(const float *data, uint8_t num, UART_HandleTypeDef *huart);

#endif
