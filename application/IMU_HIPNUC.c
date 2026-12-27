/**
  ******************************************************************************
  * @file       IMU_HIPNUC.c
  * @brief      HIPNUC 陀螺仪数据接收与解析 (软件串口 PE14 RX, 115200/8N1)
  *
  * 数据流:
  *   HIPNUC --TX--> PE14(软串口 RX: EXTI14 + TIM4 采样)
  *     --> TIM4 中断每收完 1 字节调用 IMU_HIPNUC_rx_byte()
  *     --> 逐字节组帧 (5A A5 / 长度 / CRC16 增量计算 / 数据)
  *     --> 收满 66 字节立即校验 CRC 并解析, 写入 imu_hipnuc_data
  *
  * 帧格式 (实测):
  *   [0..1] 0x5A 0xA5 | [2..3] len=60(LE) | [4..5] CRC16-XMODEM(LE) | [6..65] data
  *   data: +0..7 附加信息(跳过) | +8..19 accel xyz | +20..31 gyro xyz
  *         +32..43 姿态角 pitch, roll, yaw (°) | +44..59 四元数 w,x,y,z
  *
  * 说明: 接收和解析全部在软串口接收中断中完成, 不依赖 FreeRTOS 任务调度;
  *       每字节只做一次 CRC 字节递推(8 次移位), 收满一帧时才解析 13 个 float,
  *       中断耗时 < 2us, 不影响 115200 下一位 8.7us 的采样时序。
  ******************************************************************************
  */

#include "IMU_HIPNUC.h"
#include "main.h"
#include "bsp_soft_uart.h"
#include "cmsis_os.h"
#include <string.h>

static IMU_HIPNUC_data_t imu_hipnuc_data;

/* ---- 接收状态机 (只在软串口接收中断里访问) ---- */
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
  * @brief          接收 1 字节 (在软串口 TIM4 中断中调用), 组帧并解析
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

/**
  * @brief          模块初始化
  */
void IMU_HIPNUC_init(void)
{
    memset(&imu_hipnuc_data, 0, sizeof(imu_hipnuc_data));
    rx_state = 0;
    rx_idx = 0;
    rx_payload_len = 0;
    rx_crc = 0;

    /* 先把回调注册好, 再打开软串口接收中断 */
    soft_uart_set_rx_callback(IMU_HIPNUC_rx_byte);
    soft_uart_init();
}

/**
  * @brief          兼容旧调用: 解析已在接收中断中完成, 这里无需再做任何事
  */
void IMU_HIPNUC_update(void)
{
}

/**
  * @brief          HIPNUC 任务 (预留, 接收/解析不依赖任务)
  */
void IMU_HIPNUC_task(void const *pvParameters)
{
    (void)pvParameters;

    while (1)
    {
        osDelay(100);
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
