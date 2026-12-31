#include "usart_receive.h"
#include "usart.h"
#include "crc8_crc16.h"
#include <string.h>

/* C-board front panel UART2 = USART1. Receives the same 15-byte navigation
 * frame as Omni_Base_Nav: A5, float vx/vy/wz (little endian), CRC16. */
UART_HandleTypeDef huart1;
static volatile navigation_data_t navigation_data;
const volatile navigation_data_t *get_navigation_point(void) { return &navigation_data; }

typedef struct {
    uint32_t rx_bytes, valid_frames, crc_errors, uart_errors, last_valid_ms;
    uint32_t online;
} rx_diag_t;
volatile rx_diag_t uart2_diag;
static uint8_t frame[15];
static unsigned used;

static uint8_t finite_float(uint32_t bits)
{
    return (bits & 0x7f800000U) != 0x7f800000U;
}

void kalman_init(kalman_1d_t *kf, float Q, float R)
{
    kf->x = 0.0f; kf->P = 1.0f; kf->Q = Q; kf->R = R; kf->K = 0.0f;
}
float kalman_update(kalman_1d_t *kf, float measurement)
{
    kf->P += kf->Q;
    kf->K = kf->P / (kf->P + kf->R);
    kf->x += kf->K * (measurement - kf->x);
    kf->P *= 1.0f - kf->K;
    return kf->x;
}

static void observe_byte(uint8_t b)
{
    unsigned i;
    ++uart2_diag.rx_bytes;
    if (!used && b != 0xA5U) return;
    frame[used++] = b;
    if (used != sizeof(frame)) return;
    if (verify_CRC16_check_sum(frame, sizeof(frame))) {
        uint32_t vx_bits, vy_bits, wz_bits;
        memcpy(&vx_bits, frame + 1, 4);
        memcpy(&vy_bits, frame + 5, 4);
        memcpy(&wz_bits, frame + 9, 4);
        uart2_diag.last_valid_ms = HAL_GetTick();
        ++uart2_diag.valid_frames;
        uart2_diag.online = 1U;
        if (finite_float(vx_bits) && finite_float(vy_bits) && finite_float(wz_bits)) {
            memcpy((void *)&navigation_data.vx, &vx_bits, 4);
            memcpy((void *)&navigation_data.vy, &vy_bits, 4);
            memcpy((void *)&navigation_data.wz, &wz_bits, 4);
            navigation_data.head = 0xA5U;
            navigation_data.checksum = (uint16_t)frame[13] | ((uint16_t)frame[14] << 8);
        }
        used = 0;
        return;
    }
    ++uart2_diag.crc_errors;
    for (i = 1; i < sizeof(frame) && frame[i] != 0xA5U; ++i) {}
    used = sizeof(frame) - i;
    if (used) memmove(frame, frame + i, used);
}

/* Direct SR/DR receive only; VOFA uses HAL polling TX, never HAL RX. */
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;
    const uint32_t errors = USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE;
    if (sr & (USART_SR_RXNE | errors)) {
        uint8_t b = (uint8_t)USART1->DR;
        if (sr & errors) {
            ++uart2_diag.uart_errors;
            used = 0;
        } else observe_byte(b);
    }
}

void uart2_diag_poll(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (HAL_GetTick() - uart2_diag.last_valid_ms >= 500U) uart2_diag.online = 0U;
    __set_PRIMASK(mask);
}

void MX_USART1_UART_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    gpio.Pin = GPIO_PIN_9;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_7;
    HAL_GPIO_Init(GPIOB, &gpio);
    huart1.Instance = USART1;
    huart1.Init.BaudRate = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) { Error_Handler(); return; }
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    HAL_NVIC_SetPriority(USART1_IRQn, 10, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);
}
