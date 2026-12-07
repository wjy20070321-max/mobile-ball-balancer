/**
  ******************************************************************************
  * @file    key.h
  * @brief   带OLED模式选择功能的UI菜单与按键系统
  ******************************************************************************
  */

#ifndef __KEY_H
#define __KEY_H

#include "hardware_config.h"

// 电赛题目的工作模式统一定义
typedef enum {
    MODE_MENU = 0,         // 菜单待机模式
    MODE_TASK2_LAP,        // 要求2: A点出发循迹一圈，<=20s
    MODE_TASK3_STATIC_BALL,// 要求3: 0 -> +5cm -> -5cm，<=5s
    MODE_TASK4_TO_B,       // 要求4: A点到B点，小球居中，计时至B点
    MODE_TASK5_CENTER_LAP, // 要求5: 小球居中循迹一圈，<=30s
    MODE_TASK6_TARGET_LAP  // 要求6: 小球指定位置循迹一圈，<=30s
} System_Mode_t;

// 按键物理事件
typedef enum {
    KEY_NONE = 0,
    KEY_UP,      // PF3 - 菜单上移 / 参数加
    KEY_DOWN,    // PF5 - 菜单下移 / 参数减
    KEY_OK,      // PE4 - 确认选择 / 启动
    KEY_ACK      // PC13 - 返回 / 停止
} Key_Event_t;

// 外部可访问的系统全局状态
extern volatile System_Mode_t g_system_mode; // 当前运行状态
extern uint8_t g_menu_cursor;                // 当前菜单光标位置 (1~6)
extern volatile uint8_t g_is_running;        // 系统运行标志位 (0:停止, 1:运行中)
extern volatile float g_target_x_cm;          // 模式4的指定位置 (默认 0.0cm，可用UP/DOWN调节)

void Key_Init(void);
Key_Event_t Key_Scan(void);

/* UI 菜单与按键响应的核心处理函数 */
void Menu_Task_Processing(void);

/* 独立调试与功能演示函数 */
void Key_Menu_Test_Loop(void);

#endif /* __KEY_H */
