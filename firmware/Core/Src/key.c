/**
  ******************************************************************************
  * @file    key.c
  * @brief   H题任务菜单、按键与 OLED 计时显示
  ******************************************************************************
  */

#include "key.h"
#include "control.h"
#include "maixcam.h"
#include "motor.h"
#include "sensor_gray.h"
#include "debug_tools.h"
#include "oled.h"
#include <stdio.h>

volatile System_Mode_t g_system_mode = MODE_MENU;
volatile uint8_t g_is_running = 0U;
volatile float g_target_x_cm = 0.0f;
uint8_t g_menu_cursor = 1U;

static uint8_t s_target_config = 0U;

static int32_t Key_FloatToTenths(float value)
{
    return (value >= 0.0f) ? (int32_t)(value * 10.0f + 0.5f)
                           : (int32_t)(value * 10.0f - 0.5f);
}

static void Key_FormatTime(char *buffer, uint32_t size, uint32_t elapsed_ms)
{
    uint32_t seconds = elapsed_ms / 1000U;
    uint32_t tenths = (elapsed_ms % 1000U) / 100U;
    snprintf(buffer, size, "%02lu.%1luS", seconds, tenths);
}

static void Key_DrawMenu(void)
{
    uint8_t first = (g_menu_cursor <= 4U) ? 1U : 3U;
    uint8_t row;

    static const char *items[6] = {
        "2.LAP       20S",
        "3.BALL       5S",
        "4.TO B       8S",
        "5.CENTER    30S",
        "6.TARGET    30S",
        "DEBUG TOOLS    "
    };

    for (row = 0U; row < 4U; row++) {
        uint8_t item = first + row;
        char line[17];
        snprintf(line, sizeof(line), "%c%s", (g_menu_cursor == item) ? '>' : ' ', items[item - 1U]);
        OLED_ShowString((uint8_t)(row + 1U), 1U, line);
    }
}

static void Key_DrawTargetConfig(void)
{
    char line[17];
    int32_t tenths = Key_FloatToTenths(g_target_x_cm);
    int32_t magnitude = (tenths < 0L) ? -tenths : tenths;

    OLED_ShowString(1U, 1U, "TASK6 TARGET    ");
    snprintf(line, sizeof(line), "X:%c%ld.%1ldCM     ", (tenths < 0L) ? '-' : '+', magnitude / 10L, magnitude % 10L);
    OLED_ShowString(2U, 1U, line);
    OLED_ShowString(3U, 1U, "UP/DOWN:0.5CM  ");
    OLED_ShowString(4U, 1U, "OK:START BACK  ");
}

static void Key_DrawTask(void)
{
    char time_text[12];
    char line[17];
    const char *status_text;
    uint32_t limit_seconds = g_task_limit_ms / 1000U;

    Key_FormatTime(time_text, sizeof(time_text), g_task_display_elapsed_ms);
    switch (g_control_task_status) {
        case CONTROL_TASK_RUNNING:   status_text = "RUN"; break;
        case CONTROL_TASK_COMPLETED: status_text = "DONE"; break;
        case CONTROL_TASK_TIMEOUT:   status_text = "TIME"; break;
        case CONTROL_TASK_ABORTED:   status_text = "STOP"; break;
        default:                     status_text = "IDLE"; break;
    }

    snprintf(line, sizeof(line), "T%u %-4s %s", (unsigned int)g_system_mode + 1U, status_text, time_text);
    OLED_ShowString(1U, 1U, line);
    if (g_system_mode == MODE_TASK3_STATIC_BALL ||
        g_system_mode == MODE_TASK4_TO_B) {
        OLED_ShowString(2U, 1U, "LIMIT:OFF       ");
    } else {
        snprintf(line, sizeof(line), "LIMIT:%02lu.0S    ", limit_seconds);
        OLED_ShowString(2U, 1U, line);
    }

    if (g_system_mode == MODE_TASK2_LAP) {
        snprintf(line, sizeof(line), "G:%02X L:%03d R:%03d",
                 (unsigned int)g_gray_raw, (int)g_motor_left_pwm, (int)g_motor_right_pwm);
        OLED_ShowString(3U, 1U, line);
    } else if (g_system_mode == MODE_TASK4_TO_B) {
        snprintf(line, sizeof(line), "DIST:%ld        ", g_task_distance_ticks);
        OLED_ShowString(3U, 1U, line);
    } else {
        int32_t actual = Key_FloatToTenths(g_ball_data.x);
        int32_t target = Key_FloatToTenths(g_control_ball_target_cm);
        int32_t actual_abs = (actual < 0L) ? -actual : actual;
        int32_t target_abs = (target < 0L) ? -target : target;
        snprintf(line, sizeof(line), "X:%c%ld.%1ld T:%c%ld.%1ld",
                 (actual < 0L) ? '-' : '+', actual_abs / 10L, actual_abs % 10L,
                 (target < 0L) ? '-' : '+', target_abs / 10L, target_abs % 10L);
        OLED_ShowString(3U, 1U, line);
    }

    OLED_ShowString(4U, 1U, (g_control_task_status == CONTROL_TASK_RUNNING)
                               ? "BACK:STOP       " : "BACK:MENU       ");
}

void Key_Init(void)
{
    g_menu_cursor = 1U;
    g_system_mode = MODE_MENU;
    g_is_running = 0U;
    s_target_config = 0U;
}

Key_Event_t Key_Scan(void)
{
    static uint8_t last_raw = KEY_NONE;
    static uint8_t stable_key = KEY_NONE;
    static uint8_t stable_count = 0U;
    Key_Event_t raw = KEY_NONE;
    Key_Event_t event = KEY_NONE;

    if (HAL_GPIO_ReadPin(KEY_UP_PORT, KEY_UP_PIN) == GPIO_PIN_RESET) raw = KEY_UP;
    else if (HAL_GPIO_ReadPin(KEY_DOWN_PORT, KEY_DOWN_PIN) == GPIO_PIN_RESET) raw = KEY_DOWN;
    else if (HAL_GPIO_ReadPin(KEY_OK_PORT, KEY_OK_PIN) == GPIO_PIN_RESET) raw = KEY_OK;
    else if (HAL_GPIO_ReadPin(KEY_BACK_PORT, KEY_BACK_PIN) == GPIO_PIN_RESET) raw = KEY_ACK;

    if ((uint8_t)raw == last_raw) {
        if (stable_count < 3U) stable_count++;
    } else {
        last_raw = (uint8_t)raw;
        stable_count = 1U;
    }

    if (stable_count >= 3U && (uint8_t)raw != stable_key) {
        stable_key = (uint8_t)raw;
        if (raw != KEY_NONE) event = raw;
    }

    return event;
}

void Menu_Task_Processing(void)
{
    static uint8_t refresh = 1U;
    static uint32_t last_time_bucket = 0xFFFFFFFFU;
    static Control_TaskStatus_t last_status = (Control_TaskStatus_t)0xFFU;
    Key_Event_t key;
    uint32_t time_bucket;

    /* 调试菜单自行扫描按键，避免同一周期读取两次而吞掉事件。 */
    if (DebugTools_IsActive()) {
        DebugTools_Process();
        if (!DebugTools_IsActive()) {
            refresh = 1U;
            Key_DrawMenu();
            refresh = 0U;
        }
        return;
    }

    key = Key_Scan();
    time_bucket = g_task_display_elapsed_ms / 100U;

    if (g_is_running) {
        if (key == KEY_ACK) {
            Control_AbortTask();
            g_system_mode = MODE_MENU;
            s_target_config = 0U;
            OLED_Clear();
            Key_DrawMenu();
            last_time_bucket = 0xFFFFFFFFU;
            last_status = (Control_TaskStatus_t)0xFFU;
            refresh = 0U;
            return;
        }

        if (time_bucket != last_time_bucket || g_control_task_status != last_status) {
            refresh = 1U;
        }
        if (refresh) {
            Key_DrawTask();
            last_time_bucket = time_bucket;
            last_status = g_control_task_status;
            refresh = 0U;
        }
        return;
    }

    if (s_target_config) {
        if (key == KEY_UP) {
            g_target_x_cm += 0.5f;
            if (g_target_x_cm > 10.0f) g_target_x_cm = 10.0f;
            refresh = 1U;
        } else if (key == KEY_DOWN) {
            g_target_x_cm -= 0.5f;
            if (g_target_x_cm < -10.0f) g_target_x_cm = -10.0f;
            refresh = 1U;
        } else if (key == KEY_OK) {
            s_target_config = 0U;
            OLED_Clear();
            Control_StartTask(MODE_TASK6_TARGET_LAP);
            Key_DrawTask();
            last_time_bucket = 0U;
            last_status = g_control_task_status;
            refresh = 0U;
            return;
        } else if (key == KEY_ACK) {
            s_target_config = 0U;
            OLED_Clear();
            refresh = 1U;
        }

        if (refresh) {
            Key_DrawTargetConfig();
            refresh = 0U;
        }
        return;
    }

    if (key == KEY_UP && g_menu_cursor > 1U) {
        g_menu_cursor--;
        refresh = 1U;
    } else if (key == KEY_DOWN && g_menu_cursor < 6U) {
        g_menu_cursor++;
        refresh = 1U;
    } else if (key == KEY_OK) {
        if (g_menu_cursor == 6U) {
            DebugTools_Enter();
            refresh = 0U;
            return;
        } else if (g_menu_cursor == 5U) {
            s_target_config = 1U;
        } else {
            OLED_Clear();
            Control_StartTask((System_Mode_t)g_menu_cursor);
            Key_DrawTask();
            last_time_bucket = 0U;
            last_status = g_control_task_status;
            refresh = 0U;
            return;
        }
        refresh = 1U;
    }

    if (refresh) {
        if (s_target_config) Key_DrawTargetConfig();
        else Key_DrawMenu();
        refresh = 0U;
    }
}
