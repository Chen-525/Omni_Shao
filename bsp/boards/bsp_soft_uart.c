/**
 ******************************************************************************
 * @file    bsp_soft_uart.c
 * @brief   PE13(TX) + PE14(RX) 软件模拟串口
 *
 * 通信参数: 115200 / 8N1
 *
 * TX: DWT 周期计数器做精确位时序 (HCLK = 168MHz)
 *     bit_period = 168M / 115200 ≈ 1458 cycles
 *
 * RX: EXTI14 下降沿捕获 START bit → TIM4 定时采样 8 个数据位
 *     TIM4 @ 84MHz (APB1 timer ×2), bit_period = 84M / 115200 = 729
 *
 * 接收到的每个字节写入环形缓冲区, 上层通过 soft_uart_read() 读取原始字节流。
 *
 * 接线:
 *   外部设备 TX → PE14 (MCU RX)
 *   外部设备 RX → PE13 (MCU TX)
 *   外部设备 GND → MCU GND
 ******************************************************************************
 */

#include "bsp_soft_uart.h"
#include "main.h"

/* ================================================================
 *  时钟 & 位周期
 * ================================================================ */
#define HCLK_MHZ            168U
#define BIT_CYCLES          1458U       /* 168M / 115200 */

#define TIM4_CLK            84000000U
#define BIT_PERIOD          729U        /* 84M / 115200 */
#define BIT_1_5_PERIOD      1093U       /* 1.5 × 729 */

#define RX_BUF_MASK         (SOFT_UART_RX_BUF_SIZE - 1U)

/* ================================================================
 *  静态变量
 * ================================================================ */
static TIM_HandleTypeDef  soft_uart_htim4;

/* 接收环形缓冲区: 中断只写 head, 任务只写 tail */
static volatile uint8_t   rx_ring[SOFT_UART_RX_BUF_SIZE];
static volatile uint16_t  rx_head;
static volatile uint16_t  rx_tail;

static volatile uint8_t   rx_shift;
static volatile uint8_t   rx_bit;

/* 接收字节回调 (注册后由 TIM4 中断逐字节调用) */
static soft_uart_rx_callback_t rx_callback;

void soft_uart_set_rx_callback(soft_uart_rx_callback_t cb)
{
    rx_callback = cb;
}

/* ---- DWT 访问 ---- */
#define DWT_CTRL    (*(volatile uint32_t *)0xE0001000U)
#define DWT_CYCCNT  (*(volatile uint32_t *)0xE0001004U)
#define DEM_CR      (*(volatile uint32_t *)0xE000EDFCU)

/* ================================================================
 *  TX: 用 DWT 周期计数器做精确位延迟
 * ================================================================ */
static inline void tx_wait_cycles(uint32_t cycles)
{
    uint32_t start = DWT_CYCCNT;
    while ((DWT_CYCCNT - start) < cycles);
}

void soft_uart_send(uint8_t *data, uint16_t len)
{
    __disable_irq();   /* 关闭全局中断, 保证位时序不被抢占 */

    for (uint16_t i = 0; i < len; i++) {
        uint8_t b = data[i];

        /* START bit */
        HAL_GPIO_WritePin(SOFT_UART_PORT, SOFT_UART_TX_PIN, GPIO_PIN_RESET);
        tx_wait_cycles(BIT_CYCLES);

        /* D0..D7, LSB first */
        for (uint8_t m = 0; m < 8; m++) {
            if (b & (1 << m))
                HAL_GPIO_WritePin(SOFT_UART_PORT, SOFT_UART_TX_PIN, GPIO_PIN_SET);
            else
                HAL_GPIO_WritePin(SOFT_UART_PORT, SOFT_UART_TX_PIN, GPIO_PIN_RESET);
            tx_wait_cycles(BIT_CYCLES);
        }

        /* STOP bit */
        HAL_GPIO_WritePin(SOFT_UART_PORT, SOFT_UART_TX_PIN, GPIO_PIN_SET);
        tx_wait_cycles(BIT_CYCLES);
    }

    __enable_irq();
}

/* ================================================================
 *  接收环形缓冲区读取
 * ================================================================ */
uint16_t soft_uart_rx_available(void)
{
    uint16_t head = rx_head;
    return (uint16_t)((head - rx_tail) & RX_BUF_MASK);
}

uint16_t soft_uart_read(uint8_t *buf, uint16_t max_len)
{
    uint16_t n = 0;
    uint16_t head = rx_head;      /* 快照, 中断后续写入的字节留给下次读取 */

    while (rx_tail != head && n < max_len) {
        buf[n++] = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) & RX_BUF_MASK);
    }
    return n;
}

/* ================================================================
 *  TIM4 + GPIO 初始化
 * ================================================================ */
static void soft_uart_tim4_init(void)
{
    __HAL_RCC_TIM4_CLK_ENABLE();

    soft_uart_htim4.Instance               = TIM4;
    soft_uart_htim4.Init.Prescaler         = 0;
    soft_uart_htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    soft_uart_htim4.Init.Period            = 65535;
    soft_uart_htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    soft_uart_htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_Base_Init(&soft_uart_htim4);

    /* 这里不要提前开更新中断: TIM4 此时可能已在运行, 会立刻产生一次假采样。
       真正的更新中断由 EXTI15_10 捕获到起始位后, 经 HAL_TIM_Base_Start_IT 打开 */

    /* 最高抢占优先级: 位采样不能被 BMI088 EXTI/SPI-DMA(5)、USART3(4) 等抢占,
       采样窗口只有约 ±4us, 被抢一次就会采错位。这两个中断里不调用任何 FreeRTOS API,
       所以可以放到比 configMAX_SYSCALL_INTERRUPT_PRIORITY(5) 更高的优先级。 */
    HAL_NVIC_SetPriority(TIM4_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);
}

static void MX_SoftUART_GPIO_Init(void)
{
    __HAL_RCC_GPIOE_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};

    /* PE13 = TX, 推挽输出, 默认拉高(空闲) */
    gpio.Pin   = SOFT_UART_TX_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SOFT_UART_PORT, &gpio);
    HAL_GPIO_WritePin(SOFT_UART_PORT, SOFT_UART_TX_PIN, GPIO_PIN_SET);

    /* PE14 = RX, 上拉输入 + 下降沿中断 */
    gpio.Pin   = SOFT_UART_RX_PIN;
    gpio.Mode  = GPIO_MODE_IT_FALLING;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SOFT_UART_PORT, &gpio);

    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* ================================================================
 *  统一入口
 * ================================================================ */
void soft_uart_init(void)
{
    /* 使能 DWT 周期计数器 (调试单元, 默认开启但显式使能更安全) */
    DEM_CR   |= 0x01000000U;      /* TRCENA */
    DWT_CTRL &= ~1U;              /* 先关 */
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1U;               /* 使能 CYCCNT */

    rx_head = 0;
    rx_tail = 0;

    MX_SoftUART_GPIO_Init();
    soft_uart_tim4_init();
}

/* ================================================================
 *  EXTI15_10 IRQ: PE14 下降沿 → START bit
 *  关掉 EXTI → 启动 TIM4 等 1.5 bit 再采样 D0 中心
 * ================================================================ */
void EXTI15_10_IRQHandler(void)
{
    if ((EXTI->PR & SOFT_UART_RX_PIN) == 0U) {
        return;
    }

    EXTI->PR = SOFT_UART_RX_PIN;          /* 写 1 清标志 */
    EXTI->IMR &= ~SOFT_UART_RX_PIN;       /* 关 PE14 EXTI, 本字节收完前不再响应 */

    rx_shift = 0;
    rx_bit   = 0;

    TIM4->CNT = 0;
    TIM4->ARR = BIT_1_5_PERIOD;           /* 1.5 bit 后采 D0 中心 */
    TIM4->SR  = (uint32_t)~TIM_SR_UIF;    /* 清更新标志 */
    TIM4->DIER |= TIM_DIER_UIE;
    TIM4->CR1  |= TIM_CR1_CEN;
}

/* ================================================================
 *  TIM4 IRQ: 采样数据位
 *
 *  第 1 次触发: 距 START 下降沿 1.5 bit → 采样 D0
 *  第 2 次触发: 距上一次        1.0 bit → 采样 D1
 *  ...
 *  第 8 次触发: 采样 D7 (rx_bit == 7) 后 rx_bit == 8 → 收齐一个字节
 * ================================================================ */
void TIM4_IRQHandler(void)
{
    if ((TIM4->SR & TIM_SR_UIF) == 0U) {
        return;
    }
    TIM4->SR = (uint32_t)~TIM_SR_UIF;

    if (rx_bit == 0U) {
        /* 第一个采样点: 切换到正常位周期 */
        TIM4->ARR = BIT_PERIOD;
    }

    if (rx_bit < 8U) {
        /* 收 D0~D7: 直接读 IDR, 少一次函数调用 */
        if (SOFT_UART_PORT->IDR & SOFT_UART_RX_PIN)
            rx_shift |= (uint8_t)(1U << rx_bit);
        rx_bit++;
    }

    if (rx_bit >= 8U) {
        /* 一个字节收完: 关 TIM4 更新中断并停表 */
        TIM4->DIER &= ~TIM_DIER_UIE;
        TIM4->CR1  &= ~TIM_CR1_CEN;

        if (rx_callback != 0) {
            /* 上层注册了回调: 直接把字节交给它 (IMU_HIPNUC 在中断里完成组帧) */
            rx_callback(rx_shift);
        } else {
            uint16_t next = (uint16_t)((rx_head + 1U) & RX_BUF_MASK);
            if (next != rx_tail) {
                rx_ring[rx_head] = rx_shift;
                rx_head = next;
            }
        }

        /* 重新使能 EXTI, 等待下一字节的起始位 */
        EXTI->PR   = SOFT_UART_RX_PIN;
        EXTI->IMR |= SOFT_UART_RX_PIN;
    }
}
