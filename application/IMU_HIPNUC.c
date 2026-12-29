/**
  ******************************************************************************
  * @file       IMU_HIPNUC.c
  * @brief      PE14 输入捕获，DMA 批量接收 HIPNUC 数据，8N1
  * 帧格式 (实测):
  *   [0..1] 0x5A 0xA5 | [2..3] len=60(LE) | [4..5] CRC16-XMODEM(LE) | [6..65] data
  *   data: +0..7 附加信息(跳过) | +8..19 accel xyz | +20..31 gyro xyz
  *         +32..43 姿态角 pitch, roll, yaw (°) | +44..59 四元数 w,x,y,z
  *
  ******************************************************************************
  */

#include "IMU_HIPNUC.h"
#include "main.h"
#include "hipnuc_edges.h"
#include "cmsis_os.h"
#include <string.h>

static IMU_HIPNUC_data_t imu_hipnuc_data;

/* ---- 接收状态机 (只在TIM7 中断里访问) ---- */
static uint8_t  rx_frame[IMU_HIPNUC_FRAME_LEN];
static uint16_t rx_idx;
static uint16_t rx_payload_len;
static uint16_t rx_crc;
static uint8_t  rx_state;

/* ================================================================
 *  内部函数
 * ================================================================ */

/**
  * @brief          CRC16-XMODEM 增量计算 (poly 0x1021, init 0x0000, 不反转)
  */
static uint16_t hipnuc_crc16_update(uint16_t crc, uint8_t data)
{
    uint8_t i;

    crc ^= (uint16_t)data << 8;
    for (i = 0; i < 8; i++)
    {
        if (crc & 0x8000U)
        {
            crc = (uint16_t)((crc << 1) ^ 0x1021U);
        }
        else
        {
            crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/**
  * @brief          从 4 字节小端数据取 float
  */
static fp32 hipnuc_get_f32(const uint8_t *p)
{
    fp32 v;
    memcpy(&v, p, sizeof(fp32));
    return v;
}

/**
  * @brief          解析完整的一帧, 写入 imu_hipnuc_data
  */
static void hipnuc_parse_frame(void)
{
    const uint8_t *p = rx_frame + IMU_HIPNUC_FRAME_OVERHEAD;
    fp32 pitch_deg;
    fp32 roll_deg;
    fp32 yaw_deg;

    /* 出厂校准后的加速度 X/Y/Z (m/s2) */
    imu_hipnuc_data.accel[0] = hipnuc_get_f32(p + IMU_HIPNUC_OFF_ACCEL + 0);
    imu_hipnuc_data.accel[1] = hipnuc_get_f32(p + IMU_HIPNUC_OFF_ACCEL + 4);
    imu_hipnuc_data.accel[2] = hipnuc_get_f32(p + IMU_HIPNUC_OFF_ACCEL + 8);

    /* 出厂校准后的角速度 X/Y/Z (rad/s) */
    imu_hipnuc_data.gyro[0] = hipnuc_get_f32(p + IMU_HIPNUC_OFF_GYRO + 0);
    imu_hipnuc_data.gyro[1] = hipnuc_get_f32(p + IMU_HIPNUC_OFF_GYRO + 4);
    imu_hipnuc_data.gyro[2] = hipnuc_get_f32(p + IMU_HIPNUC_OFF_GYRO + 8);

    /* 姿态角: 协议原始顺序 pitch, roll, yaw (单位 °) */
    pitch_deg = hipnuc_get_f32(p + IMU_HIPNUC_OFF_EULER + 0);
    roll_deg  = hipnuc_get_f32(p + IMU_HIPNUC_OFF_EULER + 4);
    yaw_deg   = hipnuc_get_f32(p + IMU_HIPNUC_OFF_EULER + 8);

    /* 转成与 INS_task 一致的顺序: [0]=yaw [1]=pitch [2]=roll, 单位 rad */
    imu_hipnuc_data.angle[0] = yaw_deg   * IMU_HIPNUC_DEG_TO_RAD;
    imu_hipnuc_data.angle[1] = pitch_deg * IMU_HIPNUC_DEG_TO_RAD;
    imu_hipnuc_data.angle[2] = roll_deg  * IMU_HIPNUC_DEG_TO_RAD;

    /* 四元数 w, x, y, z */
    imu_hipnuc_data.quat[0] = hipnuc_get_f32(p + IMU_HIPNUC_OFF_QUAT + 0);
    imu_hipnuc_data.quat[1] = hipnuc_get_f32(p + IMU_HIPNUC_OFF_QUAT + 4);
    imu_hipnuc_data.quat[2] = hipnuc_get_f32(p + IMU_HIPNUC_OFF_QUAT + 8);
    imu_hipnuc_data.quat[3] = hipnuc_get_f32(p + IMU_HIPNUC_OFF_QUAT + 12);

    imu_hipnuc_data.data_valid = 1;
    imu_hipnuc_data.last_frame_ms = HAL_GetTick();
    imu_hipnuc_data.frame_cnt++;
}

/**
  * @brief          接收 1 字节 (在 TIM7 中断中调用), 组帧并解析
  */
static void IMU_HIPNUC_rx_byte(uint8_t b)
{
    switch (rx_state)
    {
    case 0: /* 找帧头 0x5A */
        if (b == IMU_HIPNUC_HEAD1)
        {
            rx_frame[0] = b;
            rx_crc = hipnuc_crc16_update(0, b);
            rx_state = 1;
        }
        break;

    case 1: /* 校验帧头 0xA5 */
        if (b == IMU_HIPNUC_HEAD2)
        {
            rx_frame[1] = b;
            rx_crc = hipnuc_crc16_update(rx_crc, b);
            rx_idx = 2;
            rx_state = 2;
        }
        else if (b != IMU_HIPNUC_HEAD1)
        {
            rx_state = 0;
        }
        /* b 仍为 0x5A 时保持在 case1, 把它当作新的帧头字节 */
        break;

    case 2: /* 长度低字节 */
        rx_frame[2] = b;
        rx_crc = hipnuc_crc16_update(rx_crc, b);
        rx_state = 3;
        break;

    case 3: /* 长度高字节 */
        rx_frame[3] = b;
        rx_crc = hipnuc_crc16_update(rx_crc, b);
        rx_payload_len = (uint16_t)((uint16_t)rx_frame[2] | ((uint16_t)b << 8));
        if (rx_payload_len != IMU_HIPNUC_PAYLOAD_LEN)
        {
            rx_state = 0;   /* 长度不对, 丢弃重新同步 */
            break;
        }
        rx_idx = 4;
        rx_state = 4;
        break;

    case 4: /* 帧体: CRC 2 字节 + 数据 60 字节 */
        rx_frame[rx_idx] = b;
        if (rx_idx >= IMU_HIPNUC_FRAME_OVERHEAD)
        {
            /* CRC 不参与自身计算 */
            rx_crc = hipnuc_crc16_update(rx_crc, b);
        }
        rx_idx++;
        if (rx_idx >= IMU_HIPNUC_FRAME_LEN)
        {
            uint16_t frame_crc = (uint16_t)((uint16_t)rx_frame[4] | ((uint16_t)rx_frame[5] << 8));
            if (rx_crc == frame_crc)
            {
                hipnuc_parse_frame();
            }
            else
            {
                imu_hipnuc_data.crc_err_cnt++;
            }
            rx_state = 0;
        }
        break;

    default:
        rx_state = 0;
        break;
    }
}

/* ================================================================
 *  对外接口
 * ================================================================ */


/* PE14 复用 TIM1_CH4，双边沿时间戳由 DMA2 流 4 通道 6 写入环形缓冲区。
 * TIM7 每帧至少检查四次，间隔上限 500 us，避免计数回绕。 */
#define EDGE_COUNT 1024U
#define POLL_US ((HIPNUC_PERIOD_US / 4U < 500U) ? HIPNUC_PERIOD_US / 4U : 500U)
static volatile uint16_t edges[EDGE_COUNT];
static uint16_t edge_read;
static hipnuc_decoder_t decoder;

static void consume_byte(int result, uint8_t byte)
{
    if (result > 0) IMU_HIPNUC_rx_byte(byte);
    else if (result < 0)
    {
        ++imu_hipnuc_data.serial_err_cnt;
        rx_state = 0;
    }
}

void TIM7_IRQHandler(void)
{
    uint16_t end, now;
    uint8_t byte = 0;
    int result;
    TIM7->SR = 0;
    /* 先取计数器再读写指针。期间刚到的边沿可能比 now 更新。 */
    now = (uint16_t)TIM1->CNT;
    end = (EDGE_COUNT - DMA2_Stream4->NDTR) & (EDGE_COUNT - 1U);
    if ((TIM1->SR & TIM_SR_CC4OF) || (DMA2->HISR & (DMA_HISR_TEIF4 | DMA_HISR_DMEIF4)))
    {
        TIM1->SR = ~TIM_SR_CC4OF;
        DMA2->HIFCR = DMA_HIFCR_CTEIF4 | DMA_HIFCR_CDMEIF4;
        decoder.active = 0;
        edge_read = end;
        consume_byte(-1, 0);
        return;
    }
    while (edge_read != end)
    {
        result = hipnuc_edge(&decoder, edges[edge_read], &byte);
        edge_read = (edge_read + 1U) & (EDGE_COUNT - 1U);
        if (result) consume_byte(result, byte);
    }
    /* 帧尾没有下一字节的起始沿，经过停止位中心后主动提交。 */
    if (decoder.active && (uint16_t)(now - decoder.start) < 32768U &&
        (uint16_t)(now - decoder.start) >= HIPNUC_STOP_TICKS)
    {
        result = hipnuc_finish(&decoder, &byte);
        consume_byte(result, byte);
    }
}

void IMU_HIPNUC_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    memset(&imu_hipnuc_data, 0, sizeof(imu_hipnuc_data));
    rx_state = 0;
    decoder.active = 0;
    edge_read = 0;
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    __HAL_RCC_TIM7_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_14;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOE, &gpio);

    /* 本工程 APB2、APB1 定时器时钟分别为 168 MHz、84 MHz。 */
    TIM1->PSC = 168000000U / HIPNUC_CAPTURE_HZ - 1U;
    TIM1->ARR = 0xFFFFU;
    TIM1->CCMR2 = TIM_CCMR2_CC4S_0;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0;
    DMA2_Stream4->CR = 0;
    while (DMA2_Stream4->CR & DMA_SxCR_EN) {}
    DMA2->HIFCR = DMA_HIFCR_CTCIF4 | DMA_HIFCR_CHTIF4 | DMA_HIFCR_CTEIF4 |
                  DMA_HIFCR_CDMEIF4 | DMA_HIFCR_CFEIF4;
    DMA2_Stream4->PAR = (uint32_t)&TIM1->CCR4;
    DMA2_Stream4->M0AR = (uint32_t)edges;
    DMA2_Stream4->NDTR = EDGE_COUNT;
    DMA2_Stream4->FCR = 0;
    DMA2_Stream4->CR = DMA_CHANNEL_6 | DMA_SxCR_PL_1 | DMA_SxCR_MSIZE_0 |
                       DMA_SxCR_PSIZE_0 | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_EN;
    TIM1->DIER = TIM_DIER_CC4DE;
    TIM1->CR1 = TIM_CR1_CEN;
    TIM1->CCER = TIM_CCER_CC4E | TIM_CCER_CC4P | TIM_CCER_CC4NP;

    TIM7->PSC = 84U - 1U;
    TIM7->ARR = POLL_US - 1U;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0;
    TIM7->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(TIM7_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
    TIM7->CR1 = TIM_CR1_CEN;
}

void IMU_HIPNUC_update(void)
{
    /* 保留旧接口，接收由 TIM7 中断完成。 */
}

void IMU_HIPNUC_task(void const *pvParameters)
{
    const volatile IMU_HIPNUC_data_t *imu = &imu_hipnuc_data;
    uint32_t start = HAL_GetTick(), count = imu->frame_cnt;
    (void)pvParameters;
    for (;;)
    {
        uint32_t now, frames, elapsed, hz;
        osDelay(1000);
        now = HAL_GetTick();
        frames = imu->frame_cnt;
        elapsed = now - start;
        if (!elapsed) continue;
        hz = ((frames - count) * 1000U + elapsed / 2U) / elapsed;
        imu_hipnuc_data.measured_hz = hz;
        imu_hipnuc_data.rate_ok = (hz * 100U >= HIPNUC_REFRESH_HZ * 95U &&
                                   hz * 100U <= HIPNUC_REFRESH_HZ * 105U);
        start = now;
        count = frames;
    }
}

/**
  * @brief          获取全部数据指针
  */
const IMU_HIPNUC_data_t *get_IMU_HIPNUC_data_point(void)
{
    return &imu_hipnuc_data;
}

/**
  * @brief          获取角速度指针, [0]=x [1]=y [2]=z, 单位 rad/s
  */
const fp32 *get_IMU_HIPNUC_gyro_point(void)
{
    return imu_hipnuc_data.gyro;
}

/**
  * @brief          获取加速度指针, [0]=x [1]=y [2]=z, 单位 m/s2
  */
const fp32 *get_IMU_HIPNUC_accel_point(void)
{
    return imu_hipnuc_data.accel;
}

/**
  * @brief          获取姿态角指针, [0]=yaw [1]=pitch [2]=roll, 单位 rad
  */
const fp32 *get_IMU_HIPNUC_angle_point(void)
{
    return imu_hipnuc_data.angle;
}

/**
  * @brief          获取四元数指针, [0]=w [1]=x [2]=y [3]=z
  */
const fp32 *get_IMU_HIPNUC_quat_point(void)
{
    return imu_hipnuc_data.quat;
}
