/**
  ******************************************************************************
  * @file    control.c
  * @brief   H题闭环控制、任务状态机与计时
  ******************************************************************************
  */

#include "control.h"
#include "ball_motion.h"
#include "motor.h"
#include "servo.h"
#include "sensor_gray.h"
#include "maixcam.h"
#include "vofa.h"
#include "main.h"
#include "tuning_config.h"

extern volatile uint32_t g_sys_ms;

/* 下列默认参数必须通过实车波形和跑道测试调整。 */
volatile PID_Controller_t g_ball_pid  = { .Kp = TUNE_BALL_KP, .Ki = TUNE_BALL_KI, .Kd = TUNE_BALL_KD, .max_integral = 0.0f, .max_output = TUNE_BALL_MAX_ANGLE };
volatile PID_Controller_t g_track_pid = { .Kp = TUNE_TRACK_KP, .Ki = TUNE_TRACK_KI, .Kd = TUNE_TRACK_KD, .max_integral = 0.0f, .max_output = TUNE_TRACK_PID_MAX };
volatile PID_Controller_t g_speed_pid = { .Kp = 1.5f,  .Ki = 0.05f, .Kd = 0.1f,  .max_integral = 300.0f, .max_output = 600.0f };

int32_t g_task4_ab_ticks = TASK4_AB_TICKS_DEFAULT;
volatile uint32_t g_task_elapsed_ms = 0U;
volatile uint32_t g_task_display_elapsed_ms = 0U;
volatile uint32_t g_task_limit_ms = 0U;
volatile Control_TaskStatus_t g_control_task_status = CONTROL_TASK_IDLE;
volatile float g_control_ball_target_cm = 0.0f;
volatile int32_t g_task_distance_ticks = 0L;
volatile float dg_task4_speed_pwm = 0.0f;
volatile uint8_t dg_task4_decelerating = 0U;
volatile float g_task4_accel_feedforward_deg = TUNE_TASK4_ACCEL_FEEDFORWARD_DEG;
volatile float g_task4_decel_feedforward_deg = TUNE_TASK4_DECEL_FEEDFORWARD_DEG;
volatile uint32_t g_task4_accel_ff_duration_ms = TUNE_TASK4_ACCEL_FF_DURATION_MS;
volatile float dg_task4_feedforward_deg = 0.0f;
volatile float g_motion_ff_speed_alpha = TUNE_MOTION_FF_SPEED_ALPHA;
volatile float g_motion_ff_accel_alpha = TUNE_MOTION_FF_ACCEL_ALPHA;
volatile float g_motion_ff_deadband_ticks = TUNE_MOTION_FF_DEADBAND_TICKS;
volatile float g_motion_ff_accel_gain = TUNE_MOTION_FF_ACCEL_GAIN;
volatile float g_motion_ff_decel_gain = TUNE_MOTION_FF_DECEL_GAIN;
volatile float g_motion_ff_max_deg = TUNE_MOTION_FF_MAX_DEG;
volatile int32_t dg_motion_ff_accel_gain_x1000 = -80L;
volatile int32_t dg_motion_ff_decel_gain_x1000 = -80L;
volatile float dg_motion_speed_ticks_10ms = 0.0f;
volatile float dg_motion_accel_ticks_10ms2 = 0.0f;
volatile float dg_motion_feedforward_deg = 0.0f;
volatile float dg_ball_target_cm = 0.0f;
volatile float dg_ball_position_cm = 0.0f;
volatile float dg_ball_error_cm = 0.0f;
volatile float dg_ball_output_deg = 0.0f;
volatile uint32_t dg_ball_servo_pulse_us = TUNE_SERVO_MID_PULSE_US;
volatile uint16_t dg_ball_stable_count = 0U;
volatile uint8_t dg_ball_phase = 0U;
volatile uint8_t dg_ball_found = 0U;
volatile uint8_t dg_task3_time_frozen = 0U;
volatile uint8_t dg_ball_hold_enable = 0U;
volatile float dg_ball_hold_target_cm = 0.0f;

static uint32_t s_task_start_ms = 0U;
static uint8_t s_left_start_line = 0U;
static uint8_t s_task3_phase = 0U;
static uint16_t s_task3_stable_count = 0U;
static uint8_t s_task2_braking = 0U;
static uint32_t s_task2_brake_start_ms = 0U;
static uint32_t s_task4_decel_start_ms = 0U;
static uint8_t s_ball_hold_active = 0U;
static float s_motion_speed_filtered = 0.0f;
static float s_motion_last_speed = 0.0f;
static float s_motion_accel_filtered = 0.0f;
static int32_t s_task56_left_ticks = 0L;
static int32_t s_task56_right_ticks = 0L;

static int32_t Control_AbsTicks(int16_t ticks)
{
    int32_t value = ticks;
    return (value < 0L) ? -value : value;
}

static uint8_t Control_IsSmoothDriveMode(System_Mode_t mode)
{
    return (mode == MODE_TASK4_TO_B ||
            mode == MODE_TASK5_CENTER_LAP ||
            mode == MODE_TASK6_TARGET_LAP) ? 1U : 0U;
}

static void Control_ResetMotionFeedforward(void)
{
    s_motion_speed_filtered = 0.0f;
    s_motion_last_speed = 0.0f;
    s_motion_accel_filtered = 0.0f;
    dg_motion_speed_ticks_10ms = 0.0f;
    dg_motion_accel_ticks_10ms2 = 0.0f;
    dg_motion_feedforward_deg = 0.0f;
}

static float Control_UpdateMotionFeedforward(int16_t left_ticks, int16_t right_ticks)
{
    float raw_speed = 0.5f * (float)(Control_AbsTicks(left_ticks) +
                                     Control_AbsTicks(right_ticks));
    float speed_alpha = g_motion_ff_speed_alpha;
    float accel_alpha = g_motion_ff_accel_alpha;
    float accel_sample;
    float feedforward = 0.0f;
    float deadband = g_motion_ff_deadband_ticks;
    float max_angle = g_motion_ff_max_deg;

    /* Integer Watch inputs avoid debugger float-edit limitations. */
    g_motion_ff_accel_gain = (float)dg_motion_ff_accel_gain_x1000 / 1000.0f;
    g_motion_ff_decel_gain = (float)dg_motion_ff_decel_gain_x1000 / 1000.0f;

    if (speed_alpha < 0.0f) speed_alpha = 0.0f;
    if (speed_alpha > 1.0f) speed_alpha = 1.0f;
    if (accel_alpha < 0.0f) accel_alpha = 0.0f;
    if (accel_alpha > 1.0f) accel_alpha = 1.0f;
    if (deadband < 0.0f) deadband = -deadband;
    if (max_angle < 0.0f) max_angle = -max_angle;

    s_motion_speed_filtered += speed_alpha * (raw_speed - s_motion_speed_filtered);
    accel_sample = s_motion_speed_filtered - s_motion_last_speed;
    s_motion_last_speed = s_motion_speed_filtered;
    s_motion_accel_filtered += accel_alpha *
                               (accel_sample - s_motion_accel_filtered);

    if (s_motion_accel_filtered > deadband) {
        feedforward = (s_motion_accel_filtered - deadband) *
                      g_motion_ff_accel_gain;
    } else if (s_motion_accel_filtered < -deadband) {
        feedforward = (s_motion_accel_filtered + deadband) *
                      g_motion_ff_decel_gain;
    }

    if (feedforward > max_angle) feedforward = max_angle;
    if (feedforward < -max_angle) feedforward = -max_angle;

    dg_motion_speed_ticks_10ms = s_motion_speed_filtered;
    dg_motion_accel_ticks_10ms2 = s_motion_accel_filtered;
    dg_motion_feedforward_deg = feedforward;
    return feedforward;
}

static float Control_SetBallAngle(float control_angle)
{
    float servo_angle = control_angle * TUNE_BALL_SERVO_DIRECTION;
    Servo_SetAngle(servo_angle);
    return servo_angle;
}

static float Control_SetBallAngleWithOffset(float control_angle, float servo_offset_deg)
{
    float servo_angle = control_angle * TUNE_BALL_SERVO_DIRECTION + servo_offset_deg;
    Servo_SetAngle(servo_angle);
    return servo_angle;
}

static uint32_t Control_GetLimitMs(System_Mode_t mode)
{
    switch (mode) {
        case MODE_TASK2_LAP:         return TASK2_TIME_LIMIT_MS;
        case MODE_TASK3_STATIC_BALL: return TASK3_TIME_LIMIT_MS;
        case MODE_TASK4_TO_B:        return 0U;
        case MODE_TASK5_CENTER_LAP:  return TASK5_TIME_LIMIT_MS;
        case MODE_TASK6_TARGET_LAP:  return TASK6_TIME_LIMIT_MS;
        default:                     return 0U;
    }
}

static void Control_FinishTask(Control_TaskStatus_t status)
{
    if (!Control_IsSmoothDriveMode(g_system_mode) || !dg_task4_decelerating) {
        g_task_elapsed_ms = g_sys_ms - s_task_start_ms;
    }
    if ((g_system_mode != MODE_TASK3_STATIC_BALL || !dg_task3_time_frozen) &&
        (!Control_IsSmoothDriveMode(g_system_mode) || !dg_task4_decelerating)) {
        g_task_display_elapsed_ms = g_task_elapsed_ms;
    }
    g_control_task_status = status;
    Motor_Stop();

    if (status != CONTROL_TASK_COMPLETED ||
        (g_system_mode != MODE_TASK3_STATIC_BALL &&
         !Control_IsSmoothDriveMode(g_system_mode))) {
        Servo_SetAngle(0.0f);
    }
}

static float Control_GetSmoothDriveSpeed(float peak_pwm, uint8_t finish_requested,
                                         float *servo_feedforward_deg,
                                         uint8_t *decel_finished)
{
    float target_speed;
    uint32_t accel_ms = TUNE_TASK4_ACCEL_MS;
    uint32_t servo_delay_ms = TUNE_TASK4_SERVO_DELAY_MS;
    uint32_t servo_duration_ms = g_task4_accel_ff_duration_ms;

    *servo_feedforward_deg = 0.0f;
    *decel_finished = 0U;

    if (!dg_task4_decelerating) {
        float accel_ratio = (accel_ms > 0U)
                          ? (float)g_task_elapsed_ms / (float)accel_ms
                          : 1.0f;
        float speed_scale;

        if (accel_ratio > 1.0f) accel_ratio = 1.0f;
        speed_scale = accel_ratio * accel_ratio * (3.0f - 2.0f * accel_ratio);
        target_speed = peak_pwm * speed_scale;

        if (servo_duration_ms > 0U &&
            g_task_elapsed_ms >= servo_delay_ms &&
            (g_task_elapsed_ms - servo_delay_ms) < servo_duration_ms) {
            float servo_progress =
                (float)(g_task_elapsed_ms - servo_delay_ms) /
                (float)servo_duration_ms;
            float phase = (servo_progress <= 0.5f)
                        ? servo_progress * 2.0f
                        : (1.0f - servo_progress) * 2.0f;
            float scale;

            if (servo_progress <= 0.5f) {
                scale = phase * phase * phase;
            } else {
                scale = phase * phase * (3.0f - 2.0f * phase);
            }
            *servo_feedforward_deg = g_task4_accel_feedforward_deg * scale;
        }

        if (finish_requested) {
            dg_task4_decelerating = 1U;
            s_task4_decel_start_ms = g_sys_ms;
            g_task_display_elapsed_ms = g_task_elapsed_ms;
            target_speed = peak_pwm;
            *servo_feedforward_deg = g_task4_decel_feedforward_deg;
        }
    } else {
        uint32_t decel_elapsed_ms = g_sys_ms - s_task4_decel_start_ms;
        if (decel_elapsed_ms >= TUNE_TASK4_DECEL_MS) {
            dg_task4_speed_pwm = 0.0f;
            dg_task4_feedforward_deg = 0.0f;
            *decel_finished = 1U;
            return 0.0f;
        }
        target_speed = peak_pwm *
            (1.0f - (float)decel_elapsed_ms / (float)TUNE_TASK4_DECEL_MS);
        *servo_feedforward_deg = g_task4_decel_feedforward_deg;
    }

    dg_task4_speed_pwm = target_speed;
    dg_task4_feedforward_deg = *servo_feedforward_deg;
    return target_speed;
}

void PID_Reset(volatile PID_Controller_t *pid)
{
    if (pid == NULL) return;

    pid->target = 0.0f;
    pid->feedback = 0.0f;
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->prev_error = 0.0f;
    pid->integral = 0.0f;
}

float PID_Calculate(volatile PID_Controller_t *pid, float target, float feedback)
{
    float output;

    if (pid == NULL) return 0.0f;

    pid->target = target;
    pid->feedback = feedback;
    pid->error = target - feedback;
    pid->integral += pid->error;

    if (pid->max_integral > 0.0f) {
        if (pid->integral > pid->max_integral) pid->integral = pid->max_integral;
        if (pid->integral < -pid->max_integral) pid->integral = -pid->max_integral;
    }

    output = pid->Kp * pid->error
           + pid->Ki * pid->integral
           + pid->Kd * (pid->error - pid->last_error);

    pid->prev_error = pid->last_error;
    pid->last_error = pid->error;

    if (pid->max_output > 0.0f) {
        if (output > pid->max_output) output = pid->max_output;
        if (output < -pid->max_output) output = -pid->max_output;
    }

    return output;
}

void Control_Init(void)
{
    PID_Reset(&g_ball_pid);
    PID_Reset(&g_track_pid);
    PID_Reset(&g_speed_pid);
    g_control_task_status = CONTROL_TASK_IDLE;
    g_task_elapsed_ms = 0U;
    g_task_display_elapsed_ms = 0U;
    g_task_limit_ms = 0U;
    g_task_distance_ticks = 0L;
    s_task56_left_ticks = 0L;
    s_task56_right_ticks = 0L;
    dg_task4_speed_pwm = 0.0f;
    dg_task4_decelerating = 0U;
    dg_task4_feedforward_deg = 0.0f;
    Control_ResetMotionFeedforward();
    g_control_ball_target_cm = 0.0f;
    dg_ball_target_cm = 0.0f;
    dg_ball_position_cm = 0.0f;
    dg_ball_error_cm = 0.0f;
    dg_ball_output_deg = 0.0f;
    dg_ball_servo_pulse_us = TUNE_SERVO_MID_PULSE_US;
    dg_ball_stable_count = 0U;
    dg_ball_phase = 0U;
    dg_ball_found = 0U;
    dg_task3_time_frozen = 0U;
    dg_ball_hold_enable = 0U;
    dg_ball_hold_target_cm = 0.0f;
    s_ball_hold_active = 0U;
    BallMotion_Reset();
}

void Control_StartTask(System_Mode_t mode)
{
    if (mode < MODE_TASK2_LAP || mode > MODE_TASK6_TARGET_LAP) return;

    /* Exit the standalone hold mode; keep the tuned PID gains in RAM. */
    dg_ball_hold_enable = 0U;
    s_ball_hold_active = 0U;
    BallMotion_Reset();
    PID_Reset(&g_track_pid);
    PID_Reset(&g_speed_pid);
    __HAL_TIM_SET_COUNTER(ENCODER_L_TIM, 0U);
    __HAL_TIM_SET_COUNTER(ENCODER_R_TIM, 0U);

    g_system_mode = mode;
    g_task_limit_ms = Control_GetLimitMs(mode);
    g_task_elapsed_ms = 0U;
    g_task_display_elapsed_ms = 0U;
    g_task_distance_ticks = 0L;
    s_task56_left_ticks = 0L;
    s_task56_right_ticks = 0L;
    g_control_ball_target_cm = (mode == MODE_TASK6_TARGET_LAP) ? g_target_x_cm : 0.0f;
    g_control_task_status = CONTROL_TASK_RUNNING;
    g_is_running = 1U;

    s_task_start_ms = g_sys_ms;
    s_left_start_line = 0U;
    s_task3_phase = 0U;
    s_task3_stable_count = 0U;
    dg_task3_time_frozen = 0U;
    s_task2_braking = 0U;
    s_task2_brake_start_ms = 0U;
    s_task4_decel_start_ms = 0U;
    dg_task4_speed_pwm = 0.0f;
    dg_task4_decelerating = 0U;
    dg_task4_feedforward_deg = 0.0f;
    Control_ResetMotionFeedforward();
    dg_ball_target_cm = 0.0f;
    dg_ball_position_cm = 0.0f;
    dg_ball_error_cm = 0.0f;
    dg_ball_output_deg = 0.0f;
    dg_ball_servo_pulse_us = TUNE_SERVO_MID_PULSE_US;
    dg_ball_stable_count = 0U;
    dg_ball_phase = 0U;
    dg_ball_found = 0U;
}

void Control_AbortTask(void)
{
    if (g_control_task_status == CONTROL_TASK_RUNNING) {
        if (!Control_IsSmoothDriveMode(g_system_mode) || !dg_task4_decelerating) {
            g_task_elapsed_ms = g_sys_ms - s_task_start_ms;
        }
        if ((g_system_mode != MODE_TASK3_STATIC_BALL || !dg_task3_time_frozen) &&
            (!Control_IsSmoothDriveMode(g_system_mode) || !dg_task4_decelerating)) {
            g_task_display_elapsed_ms = g_task_elapsed_ms;
        }
        g_control_task_status = CONTROL_TASK_ABORTED;
    } else {
        g_control_task_status = CONTROL_TASK_IDLE;
        g_task_elapsed_ms = 0U;
        g_task_display_elapsed_ms = 0U;
        g_task_limit_ms = 0U;
    }

    Motor_Stop();
    Servo_SetAngle(0.0f);
    g_is_running = 0U;
}

void Control_Task_10ms(void)
{
    float line_error;
    uint8_t is_stop_line;
    int16_t enc_l = 0;
    int16_t enc_r = 0;
    float ball_pos;
    bool ball_found;
    float target_speed = 0.0f;
    float turn_diff = 0.0f;
    float abs_line_error;
    float servo_angle;
    float task4_servo_feedforward_deg = 0.0f;
    float motion_feedforward_deg = 0.0f;
    uint8_t smooth_decel_finished = 0U;

    /* Standalone Keil Watch mode: motors remain braked while the ball holds position. */
    if (dg_ball_hold_enable != 0U) {
        Motor_Stop();
        if (!s_ball_hold_active) {
            BallMotion_Reset();
            s_ball_hold_active = 1U;
        }

        dg_ball_target_cm = dg_ball_hold_target_cm;
        dg_ball_position_cm = g_ball_data.x;
        dg_ball_error_cm = dg_ball_hold_target_cm - g_ball_data.x;
        dg_ball_found = g_ball_data.found ? 1U : 0U;
        dg_ball_phase = 0U;
        dg_ball_stable_count = 0U;

        if (g_ball_data.found) {
            servo_angle = Control_SetBallAngle(
                BallMotion_Update(dg_ball_hold_target_cm, g_ball_data.x, 1U));
            dg_ball_output_deg = servo_angle;
            dg_ball_servo_pulse_us = __HAL_TIM_GET_COMPARE(SERVO_PWM_TIM,
                                                           SERVO_PWM_CHANNEL);
        } else {
            BallMotion_Reset();
            Servo_SetAngle(0.0f);
            dg_ball_output_deg = 0.0f;
            dg_ball_servo_pulse_us = TUNE_SERVO_MID_PULSE_US;
        }
        return;
    }

    if (s_ball_hold_active) {
        s_ball_hold_active = 0U;
        BallMotion_Reset();
        Servo_SetAngle(0.0f);
    }

    if (g_control_task_status != CONTROL_TASK_RUNNING) {
        Motor_Stop();

        /* Completed ball tasks keep controlling until BACK exits the task. */
        if (g_control_task_status == CONTROL_TASK_COMPLETED &&
            g_system_mode == MODE_TASK3_STATIC_BALL && g_ball_data.found) {
            servo_angle = Control_SetBallAngle(
                BallMotion_Update(-5.0f, g_ball_data.x, 1U));
            dg_ball_output_deg = servo_angle;
            dg_ball_servo_pulse_us = __HAL_TIM_GET_COMPARE(SERVO_PWM_TIM,
                                                           SERVO_PWM_CHANNEL);
        } else if (g_control_task_status == CONTROL_TASK_COMPLETED &&
                   Control_IsSmoothDriveMode(g_system_mode)) {
            g_control_ball_target_cm = (g_system_mode == MODE_TASK6_TARGET_LAP)
                                     ? g_target_x_cm : 0.0f;
            dg_ball_target_cm = g_control_ball_target_cm;
            dg_ball_position_cm = g_ball_data.x;
            dg_ball_error_cm = g_control_ball_target_cm - g_ball_data.x;
            dg_ball_found = g_ball_data.found ? 1U : 0U;
            if (g_ball_data.found) {
                servo_angle = Control_SetBallAngle(
                    PID_Calculate(&g_ball_pid, g_control_ball_target_cm,
                                  g_ball_data.x));
                dg_ball_output_deg = servo_angle;
                dg_ball_servo_pulse_us = __HAL_TIM_GET_COMPARE(SERVO_PWM_TIM,
                                                               SERVO_PWM_CHANNEL);
            } else {
                PID_Reset(&g_ball_pid);
                Servo_SetAngle(0.0f);
                dg_ball_output_deg = 0.0f;
                dg_ball_servo_pulse_us = TUNE_SERVO_MID_PULSE_US;
            }
        }
        return;
    }

    if (!Control_IsSmoothDriveMode(g_system_mode) || !dg_task4_decelerating) {
        g_task_elapsed_ms = g_sys_ms - s_task_start_ms;
    }
    if ((g_system_mode != MODE_TASK3_STATIC_BALL || !dg_task3_time_frozen) &&
        (!Control_IsSmoothDriveMode(g_system_mode) || !dg_task4_decelerating)) {
        g_task_display_elapsed_ms = g_task_elapsed_ms;
    }
    if (g_task_limit_ms > 0U &&
        g_system_mode != MODE_TASK3_STATIC_BALL &&
        g_task_elapsed_ms >= g_task_limit_ms) {
        Control_FinishTask(CONTROL_TASK_TIMEOUT);
        return;
    }

    if (g_system_mode == MODE_TASK2_LAP && s_task2_braking) {
        if ((g_sys_ms - s_task2_brake_start_ms) < TUNE_TASK2_REVERSE_BRAKE_MS) {
            Motor_SetSpeed(-TUNE_TASK2_REVERSE_BRAKE_PWM,
                           -TUNE_TASK2_REVERSE_BRAKE_PWM);
        } else {
            Control_FinishTask(CONTROL_TASK_COMPLETED);
        }
        return;
    }

    line_error = Sensor_Gray_GetError();
    is_stop_line = (g_system_mode == MODE_TASK2_LAP)
                 ? Sensor_Gray_IsLineCount(TUNE_TASK2_STOP_SENSOR_COUNT)
                 : Sensor_Gray_IsStopLine();
    Encoder_ReadTicks(&enc_l, &enc_r);
    g_task_distance_ticks += (Control_AbsTicks(enc_l) + Control_AbsTicks(enc_r)) / 2L;
    if (g_system_mode == MODE_TASK5_CENTER_LAP ||
        g_system_mode == MODE_TASK6_TARGET_LAP) {
        s_task56_left_ticks += Control_AbsTicks(enc_l);
        s_task56_right_ticks += Control_AbsTicks(enc_r);
    }

    if (Control_IsSmoothDriveMode(g_system_mode)) {
        motion_feedforward_deg = Control_UpdateMotionFeedforward(enc_l, enc_r);
    }

    ball_pos = g_ball_data.x;
    ball_found = g_ball_data.found;

    switch (g_system_mode) {
        case MODE_TASK2_LAP:
            target_speed = TUNE_TRACK_TASK2_PWM;
            turn_diff = PID_Calculate(&g_track_pid, 0.0f, line_error);
            Servo_SetAngle(0.0f);
            if (!is_stop_line) s_left_start_line = 1U;
            if ((s_left_start_line && g_task_elapsed_ms >= 1000U && is_stop_line) ||
                g_task_elapsed_ms >= TUNE_TASK2_FORCE_STOP_MS) {
                s_task2_braking = 1U;
                s_task2_brake_start_ms = g_sys_ms;
                Motor_SetSpeed(-TUNE_TASK2_REVERSE_BRAKE_PWM,
                               -TUNE_TASK2_REVERSE_BRAKE_PWM);
                return;
            }
            break;

        case MODE_TASK3_STATIC_BALL:
            target_speed = 0.0f;
            g_control_ball_target_cm = (s_task3_phase == 0U) ? 5.0f : -5.0f;
            dg_ball_target_cm = g_control_ball_target_cm;
            dg_ball_position_cm = ball_pos;
            dg_ball_error_cm = g_control_ball_target_cm - ball_pos;
            dg_ball_phase = s_task3_phase;
            dg_ball_found = ball_found ? 1U : 0U;

            if (ball_found) {
                float error = g_control_ball_target_cm - ball_pos;

                /* Freeze only the OLED result at first entry into the final scoring zone. */
                if (s_task3_phase == 1U && !dg_task3_time_frozen &&
                    ball_pos <= -4.3f && ball_pos >= -6.0f) {
                    g_task_display_elapsed_ms = g_task_elapsed_ms;
                    dg_task3_time_frozen = 1U;
                }
                servo_angle = Control_SetBallAngle(
                    BallMotion_Update(g_control_ball_target_cm, ball_pos, 1U));
                dg_ball_output_deg = servo_angle;
                dg_ball_servo_pulse_us = __HAL_TIM_GET_COMPARE(SERVO_PWM_TIM,
                                                               SERVO_PWM_CHANNEL);

                if (dg_ball_motion_state == BALL_MOTION_HOLD &&
                    error >= -1.0f && error <= 1.0f) {
                    if (s_task3_stable_count < 1000U) s_task3_stable_count++;
                } else {
                    s_task3_stable_count = 0U;
                }
                dg_ball_stable_count = s_task3_stable_count;

                if (s_task3_phase == 0U && s_task3_stable_count >= 10U) {
                    s_task3_phase = 1U;
                    s_task3_stable_count = 0U;
                    BallMotion_Reset();
                } else if (s_task3_phase == 1U && s_task3_stable_count >= 30U) {
                    Control_FinishTask(CONTROL_TASK_COMPLETED);
                    return;
                }
            } else {
                Servo_SetAngle(0.0f);
                BallMotion_Reset();
                s_task3_stable_count = 0U;
                dg_ball_output_deg = 0.0f;
                dg_ball_servo_pulse_us = TUNE_SERVO_MID_PULSE_US;
                dg_ball_stable_count = 0U;
            }
            break;

        case MODE_TASK4_TO_B:
            target_speed = Control_GetSmoothDriveSpeed(
                TUNE_TRACK_TASK4_PWM,
                (g_task_distance_ticks >= g_task4_ab_ticks) ? 1U : 0U,
                &task4_servo_feedforward_deg, &smooth_decel_finished);
            if (smooth_decel_finished) {
                Control_FinishTask(CONTROL_TASK_COMPLETED);
                return;
            }
            turn_diff = PID_Calculate(&g_track_pid, 0.0f, line_error);
            g_control_ball_target_cm = 0.0f;
            break;

        case MODE_TASK5_CENTER_LAP:
            if ((s_task56_left_ticks + s_task56_right_ticks) / 2L >=
                TUNE_TASK56_LAP_TICKS) {
                Control_FinishTask(CONTROL_TASK_COMPLETED);
                return;
            }
            target_speed = Control_GetSmoothDriveSpeed(
                TUNE_TRACK_TASK4_PWM,
                0U,
                &task4_servo_feedforward_deg, &smooth_decel_finished);
            if (smooth_decel_finished) {
                Control_FinishTask(CONTROL_TASK_COMPLETED);
                return;
            }
            turn_diff = PID_Calculate(&g_track_pid, 0.0f, line_error);
            g_control_ball_target_cm = 0.0f;
            break;

        case MODE_TASK6_TARGET_LAP:
            if ((s_task56_left_ticks + s_task56_right_ticks) / 2L >=
                TUNE_TASK56_LAP_TICKS) {
                Control_FinishTask(CONTROL_TASK_COMPLETED);
                return;
            }
            target_speed = Control_GetSmoothDriveSpeed(
                TUNE_TRACK_TASK4_PWM,
                0U,
                &task4_servo_feedforward_deg, &smooth_decel_finished);
            if (smooth_decel_finished) {
                Control_FinishTask(CONTROL_TASK_COMPLETED);
                return;
            }
            turn_diff = PID_Calculate(&g_track_pid, 0.0f, line_error);
            g_control_ball_target_cm = g_target_x_cm;
            break;

        default:
            Control_AbortTask();
            return;
    }

    if (g_system_mode == MODE_TASK4_TO_B ||
        g_system_mode == MODE_TASK5_CENTER_LAP ||
        g_system_mode == MODE_TASK6_TARGET_LAP) {
        if (ball_found) {
            float ball_control_angle =
                PID_Calculate(&g_ball_pid, g_control_ball_target_cm, ball_pos);
            if (Control_IsSmoothDriveMode(g_system_mode)) {
                task4_servo_feedforward_deg += motion_feedforward_deg;
                dg_task4_feedforward_deg = task4_servo_feedforward_deg;
                servo_angle = Control_SetBallAngleWithOffset(
                    ball_control_angle, task4_servo_feedforward_deg);
            } else {
                servo_angle = Control_SetBallAngle(ball_control_angle);
            }
        } else {
            Servo_SetAngle(0.0f);
            PID_Reset(&g_ball_pid);
        }
    }

    /* 直线小修正，进入弯道后降速并逐级增强差速。 */
    abs_line_error = (line_error < 0.0f) ? -line_error : line_error;
    if (target_speed > 0.0f) {
        if (abs_line_error >= TUNE_TRACK_HARD_ERROR) {
            if (target_speed > TUNE_TRACK_HARD_SPEED) target_speed = TUNE_TRACK_HARD_SPEED;
            turn_diff *= TUNE_TRACK_HARD_GAIN;
        } else if (abs_line_error >= TUNE_TRACK_MID_ERROR) {
            if (target_speed > TUNE_TRACK_MID_SPEED) target_speed = TUNE_TRACK_MID_SPEED;
            turn_diff *= TUNE_TRACK_MID_GAIN;
        }

        if (turn_diff > TUNE_TRACK_FINAL_MAX) turn_diff = TUNE_TRACK_FINAL_MAX;
        if (turn_diff < -TUNE_TRACK_FINAL_MAX) turn_diff = -TUNE_TRACK_FINAL_MAX;

        /* During smooth ramps, keep both wheels forward while still steering. */
        if (Control_IsSmoothDriveMode(g_system_mode)) {
            if (turn_diff > target_speed) turn_diff = target_speed;
            if (turn_diff < -target_speed) turn_diff = -target_speed;
        }
    }

    /* 后驱布局下灰度阵列相对驱动轴的纠偏方向与原前驱布局相反。 */
    Motor_SetSpeed((int16_t)(target_speed - turn_diff),
                   (int16_t)(target_speed + turn_diff));
}

void Control_Test_Loop(void)
{
    VOFA_SendFrames(g_control_ball_target_cm, g_ball_data.x,
                    (float)__HAL_TIM_GET_COMPARE(SERVO_PWM_TIM, SERVO_PWM_CHANNEL));
    HAL_Delay(10U);
}
