/**
  ******************************************************************************
  * @file    control.h
  * @brief   核心 PID 算法与电赛任务状态机头文件
  ******************************************************************************
  */

#ifndef __CONTROL_H
#define __CONTROL_H

#include "hardware_config.h"
#include "key.h"  // 引入 key.h 获取 System_Mode_t 的定义
#include "tuning_config.h"

// PID 参数结构体
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    
    float target;       // 目标控制量
    float feedback;     // 传感器反馈量
    float error;        // 当前误差
    float last_error;   // 上一次误差 (k-1)
    float prev_error;   // 上上一次误差 (k-2)
    
    float integral;     // 积分累加量
    float max_integral; // 积分限幅
    float max_output;   // 输出限幅
} PID_Controller_t;

// 外部 PID 实例句柄声明
extern volatile PID_Controller_t g_ball_pid;  // 小球位置平衡 PID
extern volatile PID_Controller_t g_track_pid; // 循迹偏航 PID
extern volatile PID_Controller_t g_speed_pid; // 电机基础速度 PID

typedef enum {
    CONTROL_TASK_IDLE = 0,
    CONTROL_TASK_RUNNING,
    CONTROL_TASK_COMPLETED,
    CONTROL_TASK_TIMEOUT,
    CONTROL_TASK_ABORTED
} Control_TaskStatus_t;

/* 题目时限，单位 ms；任务4按到达B点计时，不使用固定超时。 */
#define TASK2_TIME_LIMIT_MS       20000U
#define TASK3_TIME_LIMIT_MS        5000U
#define TASK5_TIME_LIMIT_MS       30000U
#define TASK6_TIME_LIMIT_MS       30000U

/*
 * A->B 实际距离为 1.5m。此默认编码器计数尚未实车标定，
 * 应将 g_task4_ab_ticks 改为实测行驶 1.5m 时左右轮平均增量。
 */
#define TASK4_AB_TICKS_DEFAULT     TUNE_TASK4_AB_TICKS
extern int32_t g_task4_ab_ticks;

extern volatile uint32_t g_task_elapsed_ms;
extern volatile uint32_t g_task_display_elapsed_ms;
extern volatile uint32_t g_task_limit_ms;
extern volatile Control_TaskStatus_t g_control_task_status;
extern volatile float g_control_ball_target_cm;
extern volatile int32_t g_task_distance_ticks;
extern volatile float dg_task4_speed_pwm;
extern volatile uint8_t dg_task4_decelerating;
extern volatile float g_task4_accel_feedforward_deg;
extern volatile float g_task4_decel_feedforward_deg;
extern volatile uint32_t g_task4_accel_ff_duration_ms;
extern volatile float dg_task4_feedforward_deg;
extern volatile float g_motion_ff_speed_alpha;
extern volatile float g_motion_ff_accel_alpha;
extern volatile float g_motion_ff_deadband_ticks;
extern volatile float g_motion_ff_accel_gain;
extern volatile float g_motion_ff_decel_gain;
extern volatile float g_motion_ff_max_deg;
extern volatile int32_t dg_motion_ff_accel_gain_x1000;
extern volatile int32_t dg_motion_ff_decel_gain_x1000;
extern volatile float dg_motion_speed_ticks_10ms;
extern volatile float dg_motion_accel_ticks_10ms2;
extern volatile float dg_motion_feedforward_deg;

/* Keil Watch/Logic Analyzer variables for task 3 tuning. */
extern volatile float dg_ball_target_cm;
extern volatile float dg_ball_position_cm;
extern volatile float dg_ball_error_cm;
extern volatile float dg_ball_output_deg;
extern volatile uint32_t dg_ball_servo_pulse_us;
extern volatile uint16_t dg_ball_stable_count;
extern volatile uint8_t dg_ball_phase;
extern volatile uint8_t dg_ball_found;
extern volatile uint8_t dg_task3_time_frozen;

/* Keil Watch standalone ball-position hold mode. */
extern volatile uint8_t dg_ball_hold_enable;
extern volatile float dg_ball_hold_target_cm;

void Control_Init(void);
void Control_StartTask(System_Mode_t mode);
void Control_AbortTask(void);
void Control_Task_10ms(void);
void PID_Reset(volatile PID_Controller_t *pid);
float PID_Calculate(volatile PID_Controller_t *pid, float target, float feedback);

/* ---------------- 调试接口 ---------------- */
void Control_Test_Loop(void); // PID 与状态机闭环调试函数

#endif /* __CONTROL_H */
