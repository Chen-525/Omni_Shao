#ifndef HIPNUC_CONFIG_H
#define HIPNUC_CONFIG_H

/* 与 HIPNUC 上位机中的串口和输出频率保持一致，修改后重新编译烧录。
 * 单片机只接收数据，不向模块发送配置命令。 */
#ifndef HIPNUC_BAUD_RATE
#define HIPNUC_BAUD_RATE       921600U
#endif
#ifndef HIPNUC_REFRESH_HZ
#define HIPNUC_REFRESH_HZ      1000U
#endif

#if HIPNUC_BAUD_RATE < 9600U || HIPNUC_BAUD_RATE > 1000000U
#error "HIPNUC_BAUD_RATE must be 9600..1000000"
#endif
/* 8N1 每字节共 10 位，包含起始位和停止位。 */
#if HIPNUC_REFRESH_HZ < 1 || HIPNUC_REFRESH_HZ > 1000
#error "HIPNUC_REFRESH_HZ must be 1..1000"
#endif
#define HIPNUC_PERIOD_US ((1000000U + HIPNUC_REFRESH_HZ / 2U) / HIPNUC_REFRESH_HZ)

#endif
