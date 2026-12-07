#include "debug_tools.h"

#include "control.h"
#include "key.h"
#include "maixcam.h"
#include "motor.h"
#include "oled.h"
#include "sensor_gray.h"
#include "servo.h"
#include "tuning_config.h"
#include <stdio.h>

typedef enum {
    DEBUG_PAGE_MENU = 0,
    DEBUG_PAGE_MOTOR,
    DEBUG_PAGE_GRAY,
    DEBUG_PAGE_TRACK,
    DEBUG_PAGE_DISTANCE,
    DEBUG_PAGE_SERVO,
    DEBUG_PAGE_VISION
} DebugPage_t;

static volatile uint8_t s_active = 0U;
static DebugPage_t s_page = DEBUG_PAGE_MENU;
static uint8_t s_cursor = 1U;
static int16_t s_test_pwm = 300;
static uint8_t s_motor_running = 0U;
static int32_t s_left_ticks = 0L;
static int32_t s_right_ticks = 0L;
static uint32_t s_last_draw_ms = 0U;
static uint16_t s_servo_pulse = TUNE_SERVO_MID_PULSE_US;
static Key_Event_t s_servo_hold_key = KEY_NONE;
static uint32_t s_servo_repeat_ms = 0U;
static int16_t s_track_pwm = 250;
static uint8_t s_track_raw = 0U;
static float s_track_error = 0.0f;

static int32_t Debug_Abs16(int16_t value)
{
    return (value < 0) ? -(int32_t)value : (int32_t)value;
}

static void Debug_StopOutputs(void)
{
    Motor_Stop();
    s_motor_running = 0U;
    Servo_SetPulse(TUNE_SERVO_MID_PULSE_US);
}

static void Debug_DrawMenu(void)
{
    static const char *items[6] = {
        "MOTOR+ENC", "GRAY SENSOR", "TRACK TEST", "DIST 1.5M", "SERVO ZERO", "VISION X"
    };
    uint8_t first = (s_cursor <= 4U) ? 1U : (uint8_t)(s_cursor - 3U);
    uint8_t row;

    for (row = 0U; row < 4U; row++) {
        uint8_t item = first + row;
        char line[17];
        snprintf(line, sizeof(line), "%c%u.%s", (s_cursor == item) ? '>' : ' ',
                 (unsigned int)item, items[item - 1U]);
        OLED_ShowString((uint8_t)(row + 1U), 1U, line);
    }
}

static void Debug_DrawMotor(void)
{
    char line[17];
    snprintf(line, sizeof(line), "MOTOR SET:%03d ", (int)s_test_pwm);
    OLED_ShowString(1U, 1U, line);
    if (s_motor_running) {
        snprintf(line, sizeof(line), "OUT:%03d/%03d RUN", (int)g_motor_left_pwm,
                 (int)g_motor_right_pwm);
        OLED_ShowString(2U, 1U, line);
    } else {
        OLED_ShowString(2U, 1U, "UP/DN OK:START  ");
    }
    snprintf(line, sizeof(line), "L:%ld           ", s_left_ticks);
    OLED_ShowString(3U, 1U, line);
    snprintf(line, sizeof(line), "R:%ld BACK:MENU", s_right_ticks);
    OLED_ShowString(4U, 1U, line);
}

static void Debug_ProcessMotor(Key_Event_t key)
{
    int16_t enc_l = 0;
    int16_t enc_r = 0;

    if (!s_motor_running) {
        if (key == KEY_UP && s_test_pwm <= 949) s_test_pwm += 50;
        if (key == KEY_DOWN && s_test_pwm >= 50) s_test_pwm -= 50;
        if (key == KEY_OK) {
            __HAL_TIM_SET_COUNTER(ENCODER_L_TIM, 0U);
            __HAL_TIM_SET_COUNTER(ENCODER_R_TIM, 0U);
            s_left_ticks = 0L;
            s_right_ticks = 0L;
            s_motor_running = 1U;
            Motor_SetSpeed(s_test_pwm, s_test_pwm);
        }
    } else {
        Encoder_ReadTicks(&enc_l, &enc_r);
        s_left_ticks += Debug_Abs16(enc_l);
        s_right_ticks += Debug_Abs16(enc_r);
        if (key == KEY_OK) {
            Motor_Stop();
            s_motor_running = 0U;
        } else {
            /* Keep the standalone test output asserted every control period. */
            Motor_SetSpeed(s_test_pwm, s_test_pwm);
        }
    }
}

static void Debug_DrawGray(void)
{
    char line[17];
    uint8_t raw = Sensor_Gray_ReadRaw();
    float error = Sensor_Gray_GetError();
    int error_tenths = (int)(error * 10.0f);

    OLED_ShowString(1U, 1U, "GRAY 12345678   ");
    snprintf(line, sizeof(line), "RAW:%02X E:%+03d  ", (unsigned int)raw, error_tenths);
    OLED_ShowString(2U, 1U, line);
    snprintf(line, sizeof(line), "BITS:%u%u%u%u%u%u%u%u",
             (raw >> 0) & 1U, (raw >> 1) & 1U, (raw >> 2) & 1U, (raw >> 3) & 1U,
             (raw >> 4) & 1U, (raw >> 5) & 1U, (raw >> 6) & 1U, (raw >> 7) & 1U);
    OLED_ShowString(3U, 1U, line);
    OLED_ShowString(4U, 1U, Sensor_Gray_IsStopLine() ? "STOPLINE YES     " : "BACK:MENU       ");
}

static void Debug_ProcessTrack(Key_Event_t key)
{
    float target_speed;
    float turn_diff;
    float abs_error;

    if (!s_motor_running) {
        if (key == KEY_UP && s_track_pwm <= 949) s_track_pwm += 50;
        if (key == KEY_DOWN && s_track_pwm >= 100) s_track_pwm -= 50;
        if (key == KEY_OK) {
            PID_Reset(&g_track_pid);
            s_motor_running = 1U;
        }
    } else if (key == KEY_OK) {
        Motor_Stop();
        PID_Reset(&g_track_pid);
        s_motor_running = 0U;
    }

    s_track_error = Sensor_Gray_GetError();
    s_track_raw = g_gray_raw;
    if (!s_motor_running) return;

    target_speed = (float)s_track_pwm;
    turn_diff = PID_Calculate(&g_track_pid, 0.0f, s_track_error);
    abs_error = (s_track_error < 0.0f) ? -s_track_error : s_track_error;

    if (abs_error >= TUNE_TRACK_HARD_ERROR) {
        if (target_speed > TUNE_TRACK_HARD_SPEED) target_speed = TUNE_TRACK_HARD_SPEED;
        turn_diff *= TUNE_TRACK_HARD_GAIN;
    } else if (abs_error >= TUNE_TRACK_MID_ERROR) {
        if (target_speed > TUNE_TRACK_MID_SPEED) target_speed = TUNE_TRACK_MID_SPEED;
        turn_diff *= TUNE_TRACK_MID_GAIN;
    }

    if (turn_diff > TUNE_TRACK_FINAL_MAX) turn_diff = TUNE_TRACK_FINAL_MAX;
    if (turn_diff < -TUNE_TRACK_FINAL_MAX) turn_diff = -TUNE_TRACK_FINAL_MAX;
    Motor_SetSpeed((int16_t)(target_speed - turn_diff),
                   (int16_t)(target_speed + turn_diff));
}

static void Debug_DrawTrack(void)
{
    char line[17];
    int error_tenths = (int)(s_track_error * 10.0f);

    snprintf(line, sizeof(line), "TRACK PWM:%03d  ", (int)s_track_pwm);
    OLED_ShowString(1U, 1U, line);
    OLED_ShowString(2U, 1U, s_motor_running ? "RUN OK:STOP     " : "UP/DN OK:START  ");
    snprintf(line, sizeof(line), "G:%02X E:%+03d     ", (unsigned int)s_track_raw, error_tenths);
    OLED_ShowString(3U, 1U, line);
    snprintf(line, sizeof(line), "L:%+04d R:%+04d ", (int)g_motor_left_pwm, (int)g_motor_right_pwm);
    OLED_ShowString(4U, 1U, line);
}

static void Debug_DrawDistance(void)
{
    char line[17];
    int32_t average = (s_left_ticks + s_right_ticks) / 2L;
    snprintf(line, sizeof(line), "DIST PWM:%03d   ", (int)s_test_pwm);
    OLED_ShowString(1U, 1U, line);
    OLED_ShowString(2U, 1U, s_motor_running ? "OK:STOP AT 1.5M " : "UP/DN OK:START  ");
    snprintf(line, sizeof(line), "L:%ld R:%ld", s_left_ticks, s_right_ticks);
    OLED_ShowString(3U, 1U, line);
    snprintf(line, sizeof(line), "AVG:%ld         ", average);
    OLED_ShowString(4U, 1U, line);
}

static void Debug_ProcessDistance(Key_Event_t key)
{
    int16_t enc_l = 0;
    int16_t enc_r = 0;

    if (s_motor_running) {
        Encoder_ReadTicks(&enc_l, &enc_r);
        s_left_ticks += Debug_Abs16(enc_l);
        s_right_ticks += Debug_Abs16(enc_r);
        if (key == KEY_OK) {
            Motor_Stop();
            s_motor_running = 0U;
        }
    } else {
        if (key == KEY_UP && s_test_pwm <= 949) s_test_pwm += 50;
        if (key == KEY_DOWN && s_test_pwm >= 50) s_test_pwm -= 50;
        if (key == KEY_OK) {
            __HAL_TIM_SET_COUNTER(ENCODER_L_TIM, 0U);
            __HAL_TIM_SET_COUNTER(ENCODER_R_TIM, 0U);
            s_left_ticks = 0L;
            s_right_ticks = 0L;
            s_motor_running = 1U;
            Motor_SetSpeed(s_test_pwm, s_test_pwm);
        }
    }
}

static void Debug_AdjustServo(Key_Event_t key)
{
    if (key == KEY_UP && s_servo_pulse <= 2489U) s_servo_pulse += 10U;
    if (key == KEY_DOWN && s_servo_pulse >= 510U) s_servo_pulse -= 10U;
    if (key == KEY_OK) s_servo_pulse = TUNE_SERVO_MID_PULSE_US;
    Servo_SetPulse(s_servo_pulse);
}

static void Debug_ProcessServo(Key_Event_t key)
{
    Key_Event_t held_key = KEY_NONE;
    uint32_t now = HAL_GetTick();

    if (key == KEY_UP || key == KEY_DOWN || key == KEY_OK) {
        Debug_AdjustServo(key);
    }

    /* Allow holding UP/DOWN; Key_Scan itself intentionally reports only edges. */
    if (HAL_GPIO_ReadPin(KEY_UP_PORT, KEY_UP_PIN) == GPIO_PIN_RESET) {
        held_key = KEY_UP;
    } else if (HAL_GPIO_ReadPin(KEY_DOWN_PORT, KEY_DOWN_PIN) == GPIO_PIN_RESET) {
        held_key = KEY_DOWN;
    }

    if (held_key == KEY_NONE) {
        s_servo_hold_key = KEY_NONE;
    } else if (held_key != s_servo_hold_key) {
        s_servo_hold_key = held_key;
        s_servo_repeat_ms = now + 300U;
    } else if ((int32_t)(now - s_servo_repeat_ms) >= 0) {
        Debug_AdjustServo(held_key);
        s_servo_repeat_ms = now + 100U;
    }
}

static void Debug_DrawServo(void)
{
    char line[17];

    OLED_ShowString(1U, 1U, "SERVO ZERO TEST ");
    snprintf(line, sizeof(line), "PULSE:%04u US   ", (unsigned int)s_servo_pulse);
    OLED_ShowString(2U, 1U, line);
    OLED_ShowString(3U, 1U, "UP/DN:10 OK:DEF");
    OLED_ShowString(4U, 1U, "LEVEL->FILL MID ");
}

static void Debug_DrawVision(void)
{
    char line[17];
    int32_t x_hundredths = (int32_t)(g_ball_data.x * 100.0f);
    int32_t magnitude = (x_hundredths < 0L) ? -x_hundredths : x_hundredths;
    OLED_ShowString(1U, 1U, g_ball_data.found ? "VISION FOUND    " : "VISION LOST     ");
    snprintf(line, sizeof(line), "RAW:%d          ", (int)g_ball_data.raw_x);
    OLED_ShowString(2U, 1U, line);
    snprintf(line, sizeof(line), "X:%c%ld.%02ld CM ", (x_hundredths < 0L) ? '-' : '+',
             magnitude / 100L, magnitude % 100L);
    OLED_ShowString(3U, 1U, line);
    OLED_ShowString(4U, 1U, "PLACE 0,+-5,+-10");
}

void DebugTools_Enter(void)
{
    s_active = 1U;
    s_page = DEBUG_PAGE_MENU;
    s_cursor = 1U;
    Debug_StopOutputs();
    OLED_Clear();
    Debug_DrawMenu();
}

uint8_t DebugTools_IsActive(void)
{
    return s_active;
}

void DebugTools_Process(void)
{
    Key_Event_t key = Key_Scan();
    uint32_t now = HAL_GetTick();

    if (!s_active) return;

    if (s_page == DEBUG_PAGE_MENU) {
        if (key == KEY_UP && s_cursor > 1U) s_cursor--;
        if (key == KEY_DOWN && s_cursor < 6U) s_cursor++;
        if (key == KEY_ACK) {
            Debug_StopOutputs();
            s_active = 0U;
            OLED_Clear();
            return;
        }
        if (key == KEY_OK) {
            s_page = (DebugPage_t)s_cursor;
            s_left_ticks = 0L;
            s_right_ticks = 0L;
            s_motor_running = 0U;
            if (s_page == DEBUG_PAGE_TRACK) PID_Reset(&g_track_pid);
            s_servo_hold_key = KEY_NONE;
            s_servo_repeat_ms = 0U;
            OLED_Clear();
        } else if (key != KEY_NONE) {
            Debug_DrawMenu();
        }
        return;
    }

    if (key == KEY_ACK) {
        Debug_StopOutputs();
        s_page = DEBUG_PAGE_MENU;
        OLED_Clear();
        Debug_DrawMenu();
        return;
    }

    switch (s_page) {
        case DEBUG_PAGE_MOTOR:    Debug_ProcessMotor(key); break;
        case DEBUG_PAGE_GRAY:     break;
        case DEBUG_PAGE_TRACK:    Debug_ProcessTrack(key); break;
        case DEBUG_PAGE_DISTANCE: Debug_ProcessDistance(key); break;
        case DEBUG_PAGE_SERVO:    Debug_ProcessServo(key); break;
        case DEBUG_PAGE_VISION:   break;
        default:                  s_page = DEBUG_PAGE_MENU; break;
    }

    if (key != KEY_NONE || (now - s_last_draw_ms) >= 100U) {
        s_last_draw_ms = now;
        switch (s_page) {
            case DEBUG_PAGE_MOTOR:    Debug_DrawMotor(); break;
            case DEBUG_PAGE_GRAY:     Debug_DrawGray(); break;
            case DEBUG_PAGE_TRACK:    Debug_DrawTrack(); break;
            case DEBUG_PAGE_DISTANCE: Debug_DrawDistance(); break;
            case DEBUG_PAGE_SERVO:    Debug_DrawServo(); break;
            case DEBUG_PAGE_VISION:   Debug_DrawVision(); break;
            default:                  Debug_DrawMenu(); break;
        }
    }
}
