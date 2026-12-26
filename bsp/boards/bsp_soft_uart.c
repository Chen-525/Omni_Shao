/**
 ******************************************************************************
 * @file    bsp_soft_uart.c
 * @brief   PE13(TX) + PE14(RX) 软件模拟串口, 给树莓派视觉通信
 *
 * 通信参数: 115200 / 8N1
 *
 * TX: DWT 周期计数器做精确位时序 (HCLK = 168MHz)
 *     bit_period = 168M / 115200 ≈ 1458 cycles
 *
 * RX: EXTI14 下降沿捕获 START bit → TIM4 定时采样 8 个数据位
 *     TIM4 @ 84MHz (APB1 timer ×2), bit_period = 84M / 115200 = 729
 *
 * 树莓派接线:
 *   树莓派 TX → PE14 (MCU RX)
 *   树莓派 RX → PE13 (MCU TX)
 *   树莓派 GND → MCU GND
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

/* ================================================================
 *  静态变量
 * ================================================================ */
static TIM_HandleTypeDef  htim4;

static volatile uint8_t   rx_raw[SOFT_UART_RX_BUF_SIZE];
static volatile uint8_t   rx_data[SOFT_UART_RX_BUF_SIZE];
static volatile uint16_t  rx_len;
static volatile uint8_t   rx_rdy;

static volatile uint8_t   rx_shift;
static volatile uint8_t   rx_bit;
static volatile uint8_t   rx_csum;

/* 上层注册的逐字节回调(如 IMU_HIPNUC 组帧); NULL 时走原来的 0xAA 8 字节视觉帧 */
static soft_uart_rx_callback_t rx_callback;

#define VISION_FRAME_LEN    8       /* 树莓派 → MCU 帧长度 */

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
 *  RX 就绪 / 读取 / 清除
 * ================================================================ */
uint8_t soft_uart_rx_ready(void)
{
    return rx_rdy;
}

void soft_uart_rx_clear(void)
{
    rx_rdy = 0;
}

void soft_uart_set_rx_callback(soft_uart_rx_callback_t cb)
{
    rx_callback = cb;
}

uint16_t soft_uart_recv(uint8_t *buf, uint16_t max_len)
{
    uint16_t n = VISION_FRAME_LEN;
    if (n > max_len) n = max_len;
    for (uint16_t i = 0; i < n; i++) buf[i] = rx_data[i];
    return n;
}

/* ================================================================
 *  TIM4 + GPIO 初始化
 * ================================================================ */
static void MX_TIM4_Init(void)
{
    __HAL_RCC_TIM4_CLK_ENABLE();

    htim4.Instance               = TIM4;
    htim4.Init.Prescaler         = 0;
    htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim4.Init.Period            = 65535;
    htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_Base_Init(&htim4);

    /* 空闲时不产生更新中断, 只有检测到 START 位才在 EXTI 里打开 */
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
    __HAL_TIM_DISABLE(&htim4);

    /* 最高抢占优先级: 115200 位窗口只有 ±4us, 不能被 USART3(4)/DMA(5) 抢占 */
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

    MX_SoftUART_GPIO_Init();
    MX_TIM4_Init();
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
    EXTI->IMR &= ~SOFT_UART_RX_PIN;       /* 本字节收完前不再响应 */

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
 *  第 9 次触发: 采样 D7 (第 8 个数据位, rx_bit == 8)
 *               → 此时字节收齐, 做帧解析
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
            /* 注册了逐字节回调(IMU_HIPNUC): 直接交给上层组帧 */
            rx_callback(rx_shift);
        } else if (rx_len == 0) {
            if (rx_shift == 0xAA) {
                rx_raw[0]  = rx_shift;
                rx_csum    = rx_shift;
                rx_len     = 1;
            }
            /* 否则丢弃 */
        } else if (rx_len == 7) {
            /* 第 8 字节 = 校验和 */
            if (rx_csum == rx_shift) {
                for (uint8_t k = 0; k < 7; k++) rx_data[k] = rx_raw[k];
                rx_data[7] = rx_shift;
                rx_len     = 0;
                rx_csum    = 0;
                rx_rdy     = 1;
            } else {
                rx_len  = 0;
                rx_csum = 0;
            }
        } else {
            rx_csum += rx_shift;
            rx_raw[rx_len++] = rx_shift;
        }

        /* 重新使能 EXTI, 等待下一字节的起始位 */
        EXTI->PR   = SOFT_UART_RX_PIN;
        EXTI->IMR |= SOFT_UART_RX_PIN;
    }
}