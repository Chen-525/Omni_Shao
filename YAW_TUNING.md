# 哨兵 Yaw 控制与待标定项

适用 FOLLOW_YAW、SPIN。常规编码器模式和 Pitch 保留旧控制器。导航没有专用 Yaw 控制器，输出零。单板 CAN1 仍用 0x1FF 的字节 2、3，Yaw 反馈 0x206。Yaw 参数在 application/yaw_config.h，HIPNUC 接收参数在 application/hipnuc_config.h。VOFA 沿用原配置。

## 时序和观测

- HIPNUC 每次 CRC 正确后记录 HAL 毫秒时间，随后更新帧号。云台任务每 3 ms 读一次一致快照。新帧更新角度环，默认电机速度环、输出滤波和 CAN 仍每 3 ms 更新。切模式及恢复首帧对齐目标并清零输出。IMU 超时 50 ms 时清空该模式的 Yaw 控制器并输出零，Pitch 和底盘没有 IMU 超时联停。DBUS 报错进入 NO_MOVE。
- 在 Keil Watch 查看 yaw_ctrl.active、period_ms、updates、missed、stick、lead、rate_set、feedback、base、friction、output（均以 yaw_ctrl. 为前缀）。100 Hz 时 period_ms 约 10，持续运行 1 秒 updates 应增加约 100。missed 表示任务跳过的有效帧，串口坏帧看 imu_hipnuc_data.crc_err_cnt。切模式或超时清空控制器计数。
- HIPNUC 的 TX 仍接 PE14，保持共地。使用 TIM1_CH4 双边沿输入捕获、DMA2 Stream4 Channel6 和 TIM7，工程时钟为 TIM1 168 MHz、TIM7 84 MHz。HIPNUC 不再调用原来的 TIM4 软串口。
- 在 application/hipnuc_config.h 修改 HIPNUC_BAUD_RATE 和 HIPNUC_REFRESH_HZ。默认 921600 和 1000，原设置为 115200 和 100。修改后重新编译烧录，模块端需另行设置相同参数及原 66 字节帧格式。8N1 每帧占 660 位，1000 Hz 需要 660000 bit/s。刷新率决定 TIM7 检查间隔（每帧四次，间隔最长 500 微秒）及帧率校验目标。设置 20 Hz 或更低会触及现有 Yaw 的 50 ms 超时。
- Keil Watch 查看 imu_hipnuc_data.measured_hz（每秒有效帧数）、rate_ok（偏差不超过 5% 为 1）、serial_err_cnt（捕获或解码错误）和 crc_err_cnt。1000 Hz 下控制任务每 3 ms 取最新帧，yaw_ctrl.missed 增长正常。VOFA 仍按 100 Hz 发送，不能用显示帧率判断 IMU 帧率。
- PID 使用原工程 3 ms 离散增益，积分乘 dt/0.003，差分乘 0.003/dt。角度为 rad，角速度为 rad/s。参考车的 rpm、电流命令和本车量纲不同。满杆沿用原灵敏度约 5 rad/s。摇杆整形、速度前馈、超前限幅及位置死区已启用，位置积分与微分沿用本车零值。

## 待填参数

| 参数 | 填写依据 | 初始状态 |
|---|---|---|
| YAW_SPIN_GYRO_SIGN / YAW_SPIN_RATE_KP | 小陀螺专用世界系角速度反馈方向和比例系数 | +1 / 4500，应先低速实车验证方向 |
| YAW_SPIN_RATE_DEAD | 小陀螺世界角速度连续死区 | 0.05 rad/s |
| YAW_SPIN_SAME_DIR_DAMP | 云台沿底盘旋转方向运动时的常规速度阻尼 | 1800 |
| YAW_SPIN_RELEASE_DAMP | 拨杆回中后、云台仍沿底盘方向运动时增加的急停阻尼 | 1800，需按 VOFA 波形微调 |
| YAW_FRIC_CMD / YAW_FRIC_RAMP | 本车 0x1FF 命令幅值与过渡带 rad/s。按摇杆世界速度减去底盘估计速度计算。 | 两项均为 0 |
| YAW_GYRO_SIGN / YAW_GYRO_KP | 对照展开后的 Yaw 变化率和 gyro_z，确认轴向、符号和比例，再填 ±1 与单独标定的正增益。非零符号但 Kp 未填时输出零。 | 0 使用电机反馈 |
| YAW_NOTCH_HZ / YAW_NOTCH_Q | 本车共振中心频率、中心频率与带宽之比 | 频率 0 旁路 |
| YAW_LOWPASS_HZ | 根据本车闭环延迟和噪声谱选择截止频率 | 0 旁路 |

小陀螺模式使用 HIPNUC 世界系 Yaw 外环和 gyro Z 角速度内环，直接抑制底盘带动，不再估算底盘转速。该路径与 FOLLOW_YAW 的电机 RPM 速度环分开。YAW_SPIN_GYRO_SIGN 必须与解码的世界 Yaw 和 gyro Z 同号，首次实车测试先悬空、低速。若误差变大或输出饱和，立即断开电机使能并复核符号。松杆后保持世界目标，位置环只限制计算误差，不重写目标。VOFA 的 CH13 为 3 时，CH7/8 为角度/目标，CH9/10 为速率目标/电机速率，CH11 为输出，CH18 为 gyro Z，CH19 为世界系角速率设定，CH20 为 GM6020 相对角速率。CH21 是急停阻尼状态（1 表示触发），CH22 是额外阻尼输出分量。应同时观察 CH18 与 CH19 的极性。100 Hz 采样不能区分 50 Hz 以上的真实振动与混叠。

小陀螺松杆急停时，若实际世界角速度仍沿底盘旋转方向，额外加入 `YAW_SPIN_RELEASE_DAMP` 速度反馈制动。该项从 1800 开始，只在小陀螺模式、杆量已回中且角速度仍沿设定底盘方向时生效。调试时先低速、架空验证符号，若 CH22 与当前速度方向相反且持续超调减小，再逐步微调。若急停反向过冲或噪声/啸叫增强，应减小此值。CH11 是总输出，CH22 便于分辨新加制动是否触发。

## 离线回归

在项目根目录使用 GCC 编译 tests/yaw_test.c，包含路径为 application 和 components/controller。再加 -DTEST_GYRO 构建第二次。测试使用独立的模拟参数，不参与 Keil 固件编译。覆盖摇杆端点、角度回绕、重复帧、10 ms 切换 8 ms、超时、跳帧、计数器回绕、无效值、前馈和滤波稳态。离线测试不能验证实际闭环稳定性。

## 直驱哨兵实车记录与双轴啸叫诊断

Yaw 为 GM6020 直驱，无同步带。HIPNUC 在云台，无底盘 IMU。未确认电流模式，沿用 0x1FF。底盘指令 +4 时暂估俯视顺时针 1 圈/秒，该估值不参与输出。Yaw 运动时有啸叫，暂不沿用步兵的陷波中心。

Keil Watch 写 gimbal_capture_request = 1，等待 gimbal_capture_count 到 512。gimbal_trace 保留约 1.536 秒的控制记录，下一次触发才覆盖。每条为 ms、mode 两个 uint32，随后为 yaw_set、yaw_rate、yaw_cmd、pitch_set、pitch_rate、pitch_cmd 六个 float，共 32 字节，小端。set 为速度目标，rate 为电机反馈（rad/s），cmd 为控制输出命令，非实测电流。停机模式下 set 可能保留历史值。可从 Keil 保存整个 gimbal_trace 数组的 0x4000 字节为二进制。用 ms 检查间隔；3 ms 采样只能分析低于约 167 Hz 的控制波动，不能直接确定音频啸叫频率。
