/**
  ******************************************************************************
  * @file       IMU_HIPNUC.h
  * @brief      HIPNUC 陀螺仪数据接收与解析 (PE14 输入捕获，8N1)
  *
  * 帧格式 (由实测串口数据逆向确认):
  *   [0..1]   帧头 0x5A 0xA5
  *   [2..3]   数据长度 L (uint16, 小端), 本帧 L = 60
  *   [4..5]   CRC16-XMODEM (poly 0x1021, init 0x0000, 不反转, 无异或), 小端
  *            校验范围: 帧头 + 长度 + 数据 (跳过 CRC 本身)
  *   [6..65]  数据段 60 字节:
  *       +0..7   帧内附加信息 (不解析, 直接跳过)
  *       +8..19  float  accel_x, accel_y, accel_z   出厂校准后加速度, m/s2
  *       +20..31 float  gyro_x,  gyro_y,  gyro_z    出厂校准后角速度, rad/s
  *       +32..43 float  pitch, roll, yaw            姿态角, 单位 °  (注意顺序!)
  *       +44..59 float  qw, qx, qy, qz              四元数
  *   一帧共 6 + 60 = 66 字节。
  *
  * 数据接收方式:
  *   TIM1 捕获 PE14 双边沿，DMA 循环搬运，TIM7 定期解码。
  *   每收到一个完整帧立即校验 CRC 并更新 imu_hipnuc_data, 不依赖任务调度。
  *
  * 对外数据指针 (与 INS_task 风格一致):
  *   get_IMU_HIPNUC_gyro_point()  -> [0]=x [1]=y [2]=z      单位 rad/s
  *   get_IMU_HIPNUC_accel_point() -> [0]=x [1]=y [2]=z      单位 m/s2
  *   get_IMU_HIPNUC_angle_point() -> [0]=yaw [1]=pitch [2]=roll 单位 rad
  *   get_IMU_HIPNUC_quat_point()  -> [0]=w [1]=x [2]=y [3]=z
  ******************************************************************************
  */

#ifndef IMU_HIPNUC_H
#define IMU_HIPNUC_H

#include "struct_typedef.h"
#include "hipnuc_config.h"

/* ---- 帧常量 ---- */
#define IMU_HIPNUC_HEAD1            0x5A
#define IMU_HIPNUC_HEAD2            0xA5
#define IMU_HIPNUC_FRAME_OVERHEAD   6       /* 帧头2 + 长度2 + CRC2 */
#define IMU_HIPNUC_PAYLOAD_LEN      60
#define IMU_HIPNUC_FRAME_LEN        (IMU_HIPNUC_FRAME_OVERHEAD + IMU_HIPNUC_PAYLOAD_LEN)
#if HIPNUC_BAUD_RATE < (IMU_HIPNUC_FRAME_LEN * 10U * HIPNUC_REFRESH_HZ)
#error "HIPNUC baud rate too low for configured frame size and refresh rate"
#endif

/* ---- 帧内数据偏移 (相对数据段起始, 即整帧偏移 6) ---- */
#define IMU_HIPNUC_OFF_ACCEL        8
#define IMU_HIPNUC_OFF_GYRO         20
#define IMU_HIPNUC_OFF_EULER        32
#define IMU_HIPNUC_OFF_QUAT         44

#define IMU_HIPNUC_DEG_TO_RAD       0.017453292519943f

typedef struct
{
    fp32 gyro[3];        /* 出厂校准角速度, rad/s, [0]=x [1]=y [2]=z */
    fp32 accel[3];       /* 出厂校准加速度, m/s2,  [0]=x [1]=y [2]=z */
    fp32 angle[3];       /* 姿态角, rad, [0]=yaw [1]=pitch [2]=roll (与 INS_task 一致) */
    fp32 quat[4];        /* 四元数, [0]=w [1]=x [2]=y [3]=z */
    uint8_t  data_valid; /* 1 = 已解析到至少一帧有效数据 */
    uint32_t last_frame_ms; /* 最近一次校验通过的时间，单位 ms */
    uint32_t measured_hz;   /* 最近一个统计周期内每秒有效帧数 */
    uint8_t  rate_ok;       /* 实测帧率与配置值偏差不超过 5% */
    uint32_t frame_cnt;  /* 有效帧计数 */
    uint32_t serial_err_cnt; /* 串口解码或捕获出错次数 */
    uint32_t crc_err_cnt;/* CRC 错误计数 */
} IMU_HIPNUC_data_t;

/**
  * @brief          模块初始化: 清空数据 + 初始化输入捕获和 DMA
  * @param[in]      none
  * @retval         none
  */
extern void IMU_HIPNUC_init(void);

/**
  * @brief          兼容旧调用: 解析已经在接收中断里完成, 此函数为空操作
  * @param[in]      none
  * @retval         none
  */
extern void IMU_HIPNUC_update(void);

/**
  * @brief          HIPNUC 任务 (统计有效帧率)
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
extern void IMU_HIPNUC_task(void const *pvParameters);

/**
  * @brief          获取全部数据指针 (只读)
  */
extern const IMU_HIPNUC_data_t *get_IMU_HIPNUC_data_point(void);

/**
  * @brief          获取角速度指针, [0]=x [1]=y [2]=z, 单位 rad/s
  */
extern const fp32 *get_IMU_HIPNUC_gyro_point(void);

/**
  * @brief          获取加速度指针, [0]=x [1]=y [2]=z, 单位 m/s2
  */
extern const fp32 *get_IMU_HIPNUC_accel_point(void);

/**
  * @brief          获取姿态角指针, [0]=yaw [1]=pitch [2]=roll, 单位 rad
  */
extern const fp32 *get_IMU_HIPNUC_angle_point(void);

/**
  * @brief          获取四元数指针, [0]=w [1]=x [2]=y [3]=z
  */
extern const fp32 *get_IMU_HIPNUC_quat_point(void);

#endif /* IMU_HIPNUC_H */
