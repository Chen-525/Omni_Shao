#ifndef BSP_SOFT_UART_H
#define BSP_SOFT_UART_H

#include "struct_typedef.h"

/* ---- 硬件引脚 ---- */
#define SOFT_UART_PORT          GPIOE
#define SOFT_UART_TX_PIN        GPIO_PIN_13   /* PE13 */
#define SOFT_UART_RX_PIN        GPIO_PIN_14   /* PE14 */

/* ---- 通信参数 ---- */
#define SOFT_UART_BAUD          115200

/* ---- 接收环形缓冲区长度 (2的幂) ---- */
#define SOFT_UART_RX_BUF_SIZE   256

/* ---- API ---- */
void soft_uart_init(void);

/* 发送：主控 -> 外部设备 */
void soft_uart_send(uint8_t *data, uint16_t len);

/* 读取已接收的字节 (非阻塞), 返回本次读取的字节数
 * 注意: 返回的是原始字节流, 帧同步/校验由上层 (如 IMU_HIPNUC) 完成 */
uint16_t soft_uart_read(uint8_t *buf, uint16_t max_len);

/* 当前接收缓冲区内可读字节数 */
uint16_t soft_uart_rx_available(void);

/* 接收字节回调：每收到 1 字节就在软串口 TIM4 中断（优先级 6）里调用一次。
 * 注册后字节不再写入环形缓冲区；回调必须短小（只做缓冲/状态机，不要阻塞）。 */
typedef void (*soft_uart_rx_callback_t)(uint8_t byte);
void soft_uart_set_rx_callback(soft_uart_rx_callback_t cb);

#endif /* BSP_SOFT_UART_H */
