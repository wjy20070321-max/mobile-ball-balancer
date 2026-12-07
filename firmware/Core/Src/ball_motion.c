#include "ball_motion.h"

#include "control.h"
#include "tuning_config.h"

volatile float g_ball_pos_accel_angle_deg = TUNE_BALL_POS_ACCEL_ANGLE_DEG;
volatile float g_ball_pos_brake_angle_deg = TUNE_BALL_POS_BRAKE_ANGLE_DEG;
volatile float g_ball_pos_brake_ratio = TUNE_BALL_POS_BRAKE_RATIO;
volatile float g_ball_neg_accel_angle_deg = TUNE_BALL_NEG_ACCEL_ANGLE_DEG;
volatile float g_ball_neg_brake_angle_deg = TUNE_BALL_NEG_BRAKE_ANGLE_DEG;
volatile float g_ball_neg_brake_ratio = TUNE_BALL_NEG_BRAKE_RATIO;
volatile float g_ball_accel_min_angle_deg = TUNE_BALL_ACCEL_MIN_ANGLE_DEG;
volatile float g_ball_accel_full_distance_cm = TUNE_BALL_ACCEL_FULL_DISTANCE_CM;
volatile float g_ball_brake_min_angle_deg = TUNE_BALL_BRAKE_MIN_ANGLE_DEG;
volatile float g_ball_brake_full_distance_cm = TUNE_BALL_BRAKE_FULL_DISTANCE_CM;
volatile float g_ball_brake_reference_distance_cm = TUNE_BALL_BRAKE_REFERENCE_DISTANCE_CM;
volatile uint32_t g_ball_start_ramp_ms = TUNE_BALL_START_RAMP_MS;
volatile float g_ball_capture_error_cm = TUNE_BALL_CAPTURE_ERROR_CM;
volatile float g_ball_capture_speed_cm_s = TUNE_BALL_CAPTURE_SPEED_CM_S;
volatile float g_ball_emergency_brake_cm = TUNE_BALL_EMERGENCY_BRAKE_CM;

volatile uint8_t dg_ball_motion_state = BALL_MOTION_IDLE;
volatile float dg_ball_velocity_cm_s = 0.0f;
volatile float dg_ball_motion_start_cm = 0.0f;
volatile float dg_ball_motion_switch_cm = 0.0f;
volatile float dg_ball_motion_progress = 0.0f;
volatile float dg_ball_profile_angle_deg = 0.0f;
volatile float dg_ball_accel_peak_deg = 0.0f;
volatile float dg_ball_brake_peak_deg = 0.0f;
volatile float dg_ball_effective_brake_ratio = 0.0f;
volatile uint8_t dg_ball_emergency_brake = 0U;

static float s_target_cm = 0.0f;
static float s_last_position_cm = 0.0f;
static float s_direction = 1.0f;
static float s_total_distance_cm = 0.0f;
static float s_accel_peak_deg = 0.0f;
static float s_brake_peak_deg = 0.0f;
static float s_switch_ratio = 0.5f;
static uint8_t s_velocity_ready = 0U;
static uint8_t s_brake_cycles = 0U;
static uint32_t s_last_velocity_ms = 0U;
static uint32_t s_motion_start_ms = 0U;

static float BallMotion_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float BallMotion_Clamp(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static float BallMotion_SmoothStep(float value)
{
    float x = BallMotion_Clamp(value, 0.0f, 1.0f);
    return x * x * (3.0f - 2.0f * x);
}

/* A smooth 0 -> 1 -> 0 envelope over one half of the travel. */
static float BallMotion_HalfWave(float phase)
{
    float x = BallMotion_Clamp(phase, 0.0f, 1.0f);
    if (x <= 0.5f) return BallMotion_SmoothStep(x * 2.0f);
    return BallMotion_SmoothStep((1.0f - x) * 2.0f);
}

void BallMotion_Reset(void)
{
    dg_ball_motion_state = BALL_MOTION_IDLE;
    dg_ball_velocity_cm_s = 0.0f;
    dg_ball_motion_start_cm = 0.0f;
    dg_ball_motion_switch_cm = 0.0f;
    dg_ball_motion_progress = 0.0f;
    dg_ball_profile_angle_deg = 0.0f;
    dg_ball_accel_peak_deg = 0.0f;
    dg_ball_brake_peak_deg = 0.0f;
    dg_ball_effective_brake_ratio = 0.0f;
    dg_ball_emergency_brake = 0U;
    s_target_cm = 0.0f;
    s_last_position_cm = 0.0f;
    s_direction = 1.0f;
    s_total_distance_cm = 0.0f;
    s_accel_peak_deg = 0.0f;
    s_brake_peak_deg = 0.0f;
    s_switch_ratio = 0.5f;
    s_velocity_ready = 0U;
    s_brake_cycles = 0U;
    s_last_velocity_ms = 0U;
    s_motion_start_ms = 0U;
    PID_Reset(&g_ball_pid);
}

static void BallMotion_Start(float target_cm, float position_cm)
{
    float ratio;
    float min_angle = BallMotion_Abs(g_ball_accel_min_angle_deg);
    float max_angle;
    float min_brake = BallMotion_Abs(g_ball_brake_min_angle_deg);
    float max_brake;
    float distance_scale;
    float brake_scale;

    s_target_cm = target_cm;
    dg_ball_motion_start_cm = position_cm;
    s_total_distance_cm = BallMotion_Abs(target_cm - position_cm);
    s_direction = (target_cm >= position_cm) ? 1.0f : -1.0f;
    if (s_direction > 0.0f) {
        ratio = BallMotion_Clamp(g_ball_pos_brake_ratio, 0.20f, 0.80f);
        max_angle = BallMotion_Abs(g_ball_pos_accel_angle_deg);
        max_brake = BallMotion_Abs(g_ball_pos_brake_angle_deg);
    } else {
        ratio = BallMotion_Clamp(g_ball_neg_brake_ratio, 0.20f, 0.80f);
        max_angle = BallMotion_Abs(g_ball_neg_accel_angle_deg);
        max_brake = BallMotion_Abs(g_ball_neg_brake_angle_deg);
    }
    if (s_total_distance_cm > BallMotion_Abs(g_ball_brake_reference_distance_cm) &&
        BallMotion_Abs(g_ball_brake_reference_distance_cm) > 0.01f) {
        float brake_distance = (1.0f - ratio) *
                               BallMotion_Abs(g_ball_brake_reference_distance_cm);
        ratio = 1.0f - brake_distance / s_total_distance_cm;
    }
    s_switch_ratio = BallMotion_Clamp(ratio, 0.20f, 0.80f);
    dg_ball_effective_brake_ratio = s_switch_ratio;
    if (min_angle > max_angle) min_angle = max_angle;
    distance_scale = (g_ball_accel_full_distance_cm > 0.01f)
                   ? BallMotion_Clamp(s_total_distance_cm /
                                      g_ball_accel_full_distance_cm, 0.0f, 1.0f)
                   : 1.0f;
    s_accel_peak_deg = min_angle + (max_angle - min_angle) * distance_scale;
    dg_ball_accel_peak_deg = s_accel_peak_deg;
    if (min_brake > max_brake) min_brake = max_brake;
    brake_scale = (g_ball_brake_full_distance_cm > 0.01f)
                ? BallMotion_Clamp(s_total_distance_cm /
                                   g_ball_brake_full_distance_cm, 0.0f, 1.0f)
                : 1.0f;
    s_brake_peak_deg = min_brake + (max_brake - min_brake) * brake_scale;
    dg_ball_brake_peak_deg = s_brake_peak_deg;
    dg_ball_motion_switch_cm = position_cm +
                               s_direction * s_total_distance_cm * s_switch_ratio;
    s_brake_cycles = 0U;
    s_motion_start_ms = HAL_GetTick();
    PID_Reset(&g_ball_pid);

    if (s_total_distance_cm <= g_ball_capture_error_cm) {
        dg_ball_motion_state = BALL_MOTION_HOLD;
    } else {
        dg_ball_motion_state = BALL_MOTION_ACCEL;
    }
}

float BallMotion_Update(float target_cm, float position_cm, uint8_t found)
{
    float error;
    float travelled;
    float switch_distance;
    float switch_ratio;
    float progress;
    float phase;
    float profile_angle;
    float remaining;
    float outward_speed;
    float speed_abs;
    uint32_t now = HAL_GetTick();

    if (!found) {
        BallMotion_Reset();
        return 0.0f;
    }

    if (!s_velocity_ready) {
        s_last_position_cm = position_cm;
        s_last_velocity_ms = now;
        s_velocity_ready = 1U;
    } else if (BallMotion_Abs(position_cm - s_last_position_cm) >= 0.005f) {
        uint32_t elapsed_ms = now - s_last_velocity_ms;
        if (elapsed_ms > 0U) {
            float instant_velocity = (position_cm - s_last_position_cm) *
                                     (1000.0f / (float)elapsed_ms);
            dg_ball_velocity_cm_s += TUNE_BALL_VELOCITY_ALPHA *
                                     (instant_velocity - dg_ball_velocity_cm_s);
        }
        s_last_position_cm = position_cm;
        s_last_velocity_ms = now;
    } else if ((now - s_last_velocity_ms) >= 150U) {
        dg_ball_velocity_cm_s = 0.0f;
    }

    if (dg_ball_motion_state == BALL_MOTION_IDLE ||
        BallMotion_Abs(target_cm - s_target_cm) > 0.05f) {
        BallMotion_Start(target_cm, position_cm);
    }

    error = target_cm - position_cm;
    remaining = error * s_direction;
    outward_speed = dg_ball_velocity_cm_s * s_direction;
    speed_abs = BallMotion_Abs(dg_ball_velocity_cm_s);
    travelled = (position_cm - dg_ball_motion_start_cm) * s_direction;
    switch_ratio = s_switch_ratio;
    switch_distance = s_total_distance_cm * switch_ratio;
    progress = (s_total_distance_cm > 0.001f)
             ? BallMotion_Clamp(travelled / s_total_distance_cm, 0.0f, 1.0f)
             : 1.0f;

    /* At standstill, ramp into the first-quarter peak so position feedback can start moving. */
    if (progress < switch_ratio * 0.5f && g_ball_start_ramp_ms > 0U) {
        float startup_progress = switch_ratio * 0.5f *
            BallMotion_Clamp((float)(now - s_motion_start_ms) /
                             (float)g_ball_start_ramp_ms, 0.0f, 1.0f);
        if (startup_progress > progress) progress = startup_progress;
    }
    dg_ball_motion_progress = progress;
    dg_ball_emergency_brake = 0U;

    if (dg_ball_motion_state == BALL_MOTION_ACCEL) {
        if (remaining <= 0.0f || travelled >= switch_distance) {
            dg_ball_motion_state = BALL_MOTION_BRAKE;
            s_brake_cycles = 0U;
        }
    }

    if (dg_ball_motion_state == BALL_MOTION_BRAKE) {
        if (s_brake_cycles < 255U) s_brake_cycles++;
        if ((BallMotion_Abs(error) <= g_ball_capture_error_cm &&
             speed_abs <= g_ball_capture_speed_cm_s) ||
            (progress >= 0.90f && s_brake_cycles >= 5U &&
             speed_abs <= g_ball_capture_speed_cm_s) ||
            (remaining <= 0.0f && outward_speed <= 0.0f)) {
            dg_ball_motion_state = BALL_MOTION_HOLD;
            PID_Reset(&g_ball_pid);
        }
    }

    switch ((BallMotionState_t)dg_ball_motion_state) {
        case BALL_MOTION_ACCEL:
            phase = progress / switch_ratio;
            profile_angle = s_direction * s_accel_peak_deg *
                            BallMotion_HalfWave(phase);
            break;
        case BALL_MOTION_BRAKE:
            if (remaining <= BallMotion_Abs(g_ball_emergency_brake_cm) &&
                outward_speed > g_ball_capture_speed_cm_s) {
                /* Near the boundary, keep full reverse tilt until outward speed is safe. */
                profile_angle = -s_direction * s_brake_peak_deg;
                dg_ball_emergency_brake = 1U;
            } else {
                phase = (progress - switch_ratio) / (1.0f - switch_ratio);
                profile_angle = -s_direction * s_brake_peak_deg *
                                BallMotion_HalfWave(phase);
            }
            break;
        case BALL_MOTION_HOLD:
            profile_angle = PID_Calculate(&g_ball_pid, target_cm, position_cm);
            break;
        default:
            profile_angle = 0.0f;
            break;
    }

    dg_ball_profile_angle_deg = profile_angle;
    return profile_angle;
}
