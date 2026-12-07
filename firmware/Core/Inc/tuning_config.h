#ifndef __TUNING_CONFIG_H
#define __TUNING_CONFIG_H

/* 电机：同一 PWM 下若左右编码器计数不同，在这里填写补偿系数。 */
#define TUNE_MOTOR_LEFT_SCALE         1.00f
#define TUNE_MOTOR_RIGHT_SCALE        0.90f

/* 巡线：直行基础 PWM 与 PID。 */
#define TUNE_TRACK_TASK2_PWM          350.0f
#define TUNE_TRACK_TASK4_PWM          255.0f
#define TUNE_TRACK_BALANCE_PWM        350.0f
#define TUNE_TRACK_KP                  20.0f
#define TUNE_TRACK_KI                   0.0f
#define TUNE_TRACK_KD                   15.0f
#define TUNE_TRACK_PID_MAX            160.0f

/* 巡线：偏差越大，降速越多、差速越强。 */
#define TUNE_TRACK_MID_ERROR            1.5f
#define TUNE_TRACK_MID_SPEED          380.0f
#define TUNE_TRACK_MID_GAIN             1.05f
#define TUNE_TRACK_HARD_ERROR           2.5f
#define TUNE_TRACK_HARD_SPEED         300.0f
#define TUNE_TRACK_HARD_GAIN            1.45f
#define TUNE_TRACK_FINAL_MAX          180.0f

/* 任务4：缓慢起步，到达B点后继续巡线并线性减速停车。 */
#define TUNE_TASK4_ACCEL_MS           4500U
#define TUNE_TASK4_DECEL_MS           4000U
#define TUNE_TASK4_SERVO_DELAY_MS      1400U
#define TUNE_TASK4_ACCEL_FF_DURATION_MS 2000U
#define TUNE_TASK4_ACCEL_FEEDFORWARD_DEG -1.0f
#define TUNE_TASK4_DECEL_FEEDFORWARD_DEG  0.5f

/* Encoder-based longitudinal motion compensation (calibratable defaults). */
#define TUNE_MOTION_FF_SPEED_ALPHA          0.35f
#define TUNE_MOTION_FF_ACCEL_ALPHA          0.25f
#define TUNE_MOTION_FF_DEADBAND_TICKS       0.08f
#define TUNE_MOTION_FF_ACCEL_GAIN          -0.08f
#define TUNE_MOTION_FF_DECEL_GAIN          -0.08f
#define TUNE_MOTION_FF_MAX_DEG              0.40f

/* 灰度：1=检测黑线时输出高电平，0=检测黑线时输出低电平。 */
#define TUNE_GRAY_LINE_IS_HIGH           1U
#define TUNE_GRAY_STOP_SENSOR_COUNT      5U
#define TUNE_TASK2_STOP_SENSOR_COUNT     3U

/* 任务2兜底停车及主动反向制动。10% PWM=100/999，持续时间先用200ms实测。 */
#define TUNE_TASK2_FORCE_STOP_MS       19850U
#define TUNE_TASK2_REVERSE_BRAKE_PWM     200
#define TUNE_TASK2_REVERSE_BRAKE_MS      200U

/* 灰度探头实际为中间密、两侧疏，权值按横向位置非线性增大。 */
#define TUNE_GRAY_POS_1                  -5.0f
#define TUNE_GRAY_POS_2                  -3.2f
#define TUNE_GRAY_POS_3                  -1.7f
#define TUNE_GRAY_POS_4                  -0.5f
#define TUNE_GRAY_POS_5                   0.5f
#define TUNE_GRAY_POS_6                   1.7f
#define TUNE_GRAY_POS_7                   3.2f
#define TUNE_GRAY_POS_8                   5.0f
#define TUNE_GRAY_LOST_STEP                0.5f
#define TUNE_GRAY_LOST_MAX                 6.0f

/* 任务4：实测行驶 1.5m 时左右编码器绝对增量的平均值。 */
#define TUNE_TASK4_AB_TICKS          10488L

/* 任务5/6：实测完整一圈左右编码器增量平均值。 */
#define TUNE_TASK56_LAP_TICKS        46650L

/* 当前结构实测水平中位。两侧角度比例仍可在 Keil Watch 中单独校准。 */
#define TUNE_SERVO_MID_PULSE_US       1760U
#define TUNE_SERVO_POSITIVE_US_PER_DEG -113.3333f
#define TUNE_SERVO_NEGATIVE_US_PER_DEG  -86.6667f
#define TUNE_SERVO_MAX_DEG                5.0f
#define TUNE_SERVO_MIN_DEG               -5.0f

/* 视觉：x_cm = (raw_x - 零点原始值) / 每厘米原始值。 */
#define TUNE_VISION_ZERO_RAW             0.0f
#define TUNE_VISION_RAW_PER_CM          100.0f

/* 滚球位置 PID：2026-07-30 实机调试暂定值。 */
#define TUNE_BALL_KP                      0.7f
#define TUNE_BALL_KI                      0.001f
#define TUNE_BALL_KD                     10.0f
#define TUNE_BALL_MAX_ANGLE               3.0f
#define TUNE_BALL_SERVO_DIRECTION        -1.0f

/* 滚球点到点：正、负方向分别调最大加速角、最大制动角和制动时机。 */
#define TUNE_BALL_POS_ACCEL_ANGLE_DEG      1.5f
#define TUNE_BALL_POS_BRAKE_ANGLE_DEG      0.5f
#define TUNE_BALL_POS_BRAKE_RATIO          0.45f
#define TUNE_BALL_NEG_ACCEL_ANGLE_DEG      0.8f
#define TUNE_BALL_NEG_BRAKE_ANGLE_DEG      1.5f
#define TUNE_BALL_NEG_BRAKE_RATIO          0.19f
#define TUNE_BALL_ACCEL_MIN_ANGLE_DEG      0.4f
#define TUNE_BALL_ACCEL_FULL_DISTANCE_CM  8.0f
#define TUNE_BALL_BRAKE_MIN_ANGLE_DEG      0.2f
#define TUNE_BALL_BRAKE_FULL_DISTANCE_CM  8.0f
/* 正负方向参数按5cm行程标定；更长行程保持相同的剩余制动距离。 */
#define TUNE_BALL_BRAKE_REFERENCE_DISTANCE_CM 5.0f
#define TUNE_BALL_START_RAMP_MS            1000U
#define TUNE_BALL_CAPTURE_ERROR_CM          0.25f
#define TUNE_BALL_CAPTURE_SPEED_CM_S        0.8f
#define TUNE_BALL_EMERGENCY_BRAKE_CM        0.5f
#define TUNE_BALL_VELOCITY_ALPHA            0.25f

#endif /* __TUNING_CONFIG_H */
