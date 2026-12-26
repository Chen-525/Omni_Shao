#ifndef BSP_SOFT_UART_H
#define BSP_SOFT_UART_H

#include "struct_typedef.h"

/* ---- 硬件引脚 ---- */
#define SOFT_UART_PORT          GPIOE
#define SOFT_UART_TX_PIN        GPIO_PIN_13   /* PE13 */
#define SOFT_UART_RX_PIN        GPIO_PIN_14   /* PE14 */

/* ---- 通信参数 ---- */
#define SOFT_UART_BAUD          115200

/* ---- 接收缓冲区 ---- */
#define SOFT_UART_RX_BUF_SIZE   64

/* ---- API ---- */
void soft_uart_init(void);

/* 发送：主控 -> 树莓派 (CC 01 CD / BB 01 BC) */
void soft_uart_send(uint8_t *data, uint16_t len);

/* 接收查询：非阻塞, 返回本次读取的字节数 */
uint16_t soft_uart_recv(uint8_t *buf, uint16_t max_len);

/* 接收就绪标志：1=有新帧待消费 */
uint8_t soft_uart_rx_ready(void);

/* 消费后清除标志 */
void soft_uart_rx_clear(void);

/* 接收字节回调: 注册后(在 TIM4 接收中断里)每收到 1 字节立即调用,
   此时不再写入 0xAA 视觉帧缓存; 传 NULL 恢复原来的缓存方式 */
typedef void (*soft_uart_rx_callback_t)(uint8_t byte);
void soft_uart_set_rx_callback(soft_uart_rx_callback_t cb);

#endif /* BSP_SOFT_UART_H */