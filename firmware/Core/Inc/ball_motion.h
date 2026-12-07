#ifndef __BALL_MOTION_H
#define __BALL_MOTION_H

#include "stm32f4xx_hal.h"

typedef enum {
    BALL_MOTION_IDLE = 0,
    BALL_MOTION_ACCEL,
    BALL_MOTION_BRAKE,
    BALL_MOTION_HOLD
} BallMotionState_t;

/* Keil Watch tuning inputs. The controller reads these values but never rewrites them. */
extern volatile float g_ball_pos_accel_angle_deg;
extern volatile float g_ball_pos_brake_angle_deg;
extern volatile float g_ball_pos_brake_ratio;
extern volatile float g_ball_neg_accel_angle_deg;
extern volatile float g_ball_neg_brake_angle_deg;
extern volatile float g_ball_neg_brake_ratio;
extern volatile float g_ball_accel_min_angle_deg;
extern volatile float g_ball_accel_full_distance_cm;
extern volatile float g_ball_brake_min_angle_deg;
extern volatile float g_ball_brake_full_distance_cm;
extern volatile float g_ball_brake_reference_distance_cm;
extern volatile uint32_t g_ball_start_ramp_ms;
extern volatile float g_ball_capture_error_cm;
extern volatile float g_ball_capture_speed_cm_s;
extern volatile float g_ball_emergency_brake_cm;

/* Keil Watch observations. */
extern volatile uint8_t dg_ball_motion_state;
extern volatile float dg_ball_velocity_cm_s;
extern volatile float dg_ball_motion_start_cm;
extern volatile float dg_ball_motion_switch_cm;
extern volatile float dg_ball_motion_progress;
extern volatile float dg_ball_profile_angle_deg;
extern volatile float dg_ball_accel_peak_deg;
extern volatile float dg_ball_brake_peak_deg;
extern volatile float dg_ball_effective_brake_ratio;
extern volatile uint8_t dg_ball_emergency_brake;

void BallMotion_Reset(void);
float BallMotion_Update(float target_cm, float position_cm, uint8_t found);

#endif /* __BALL_MOTION_H */
