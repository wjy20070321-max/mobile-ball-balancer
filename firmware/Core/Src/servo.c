/**
  ******************************************************************************
  * @file    servo.c
  * @brief   PWM舵机驱动实现 (PA15 / TIM2_CH1)
  ******************************************************************************
  */

#include "servo.h"
#include "oled.h"
#include "vofa.h"
#include "key.h"
#include "tuning_config.h"
#include <stdio.h>

volatile float g_servo_positive_us_per_deg = TUNE_SERVO_POSITIVE_US_PER_DEG;
volatile float g_servo_negative_us_per_deg = TUNE_SERVO_NEGATIVE_US_PER_DEG;

/**
  * @brief  舵机外设 PWM 初始化
  */
void Servo_Init(void) {
    // 启动 TIM2 Channel 1 PWM 输出 (对应 PA15 引脚)
    HAL_TIM_PWM_Start(SERVO_PWM_TIM, SERVO_PWM_CHANNEL);
    
    // 默认恢复到水平中位 (0°)
    Servo_SetAngle(0.0f);
}

/**
  * @brief  设置舵机脉冲宽度 (单位: 微秒 us)
  * @param  pulse_us 脉宽范围约为 500us ~ 2500us
  */
void Servo_SetPulse(uint32_t pulse_us) {
    // 基础安全限幅 (对应 50Hz 周期中的 0.5ms ~ 2.5ms)
    if (pulse_us < 500)  pulse_us = 500;
    if (pulse_us > 2500) pulse_us = 2500;

    // CubeMX 中 TIM2 配置 ARR=19999, PSC=83，所以 1 Count = 1us
    __HAL_TIM_SET_COMPARE(SERVO_PWM_TIM, SERVO_PWM_CHANNEL, pulse_us);
}

/**
  * @brief  设置摆杆倾斜角度
  * @param  angle_deg 角度值 (范围 -15.0° 到 +15.0°，0.0° 表示水平)
  */
void Servo_SetAngle(float angle_deg) {
    // 1. 软件安全角度限幅
    if (angle_deg > SERVO_ANGLE_MAX_DEG) angle_deg = SERVO_ANGLE_MAX_DEG;
    if (angle_deg < SERVO_ANGLE_MIN_DEG) angle_deg = SERVO_ANGLE_MIN_DEG;

    // 连杆两侧机械增益可能不同，因此正、负角度分别映射。
    float us_per_deg = (angle_deg >= 0.0f) ? g_servo_positive_us_per_deg
                                           : g_servo_negative_us_per_deg;
    float calculated_pulse = (float)SERVO_MID_PULSE_US + (angle_deg * us_per_deg);

    Servo_SetPulse((uint32_t)calculated_pulse);
}

/* ============================================================================
   舵机模块独立调试接口
   ============================================================================ */
/**
  * @brief  舵机独立测试函数
  * @note   允许通过 UP/DOWN 按键手动以 0.5° 为步进微调摆杆倾角，验证舵机零点与限幅范围
  */
void Servo_Test_Loop(void) {
    static float test_angle = 0.0f;
    Key_Event_t key = Key_Scan();

    // 1. 按键控制角度加减
    if (key == KEY_UP) {
        test_angle += 0.5f;
        if (test_angle > SERVO_ANGLE_MAX_DEG) test_angle = SERVO_ANGLE_MAX_DEG;
    } else if (key == KEY_DOWN) {
        test_angle -= 0.5f;
        if (test_angle < SERVO_ANGLE_MIN_DEG) test_angle = SERVO_ANGLE_MIN_DEG;
    } else if (key == KEY_ACK) {
        test_angle = 0.0f; // 归零中位
    }

    // 执行角度输出
    Servo_SetAngle(test_angle);

    // 2. OLED 屏实时显示当前的设定角度与实际 Pulse 输出
    uint32_t current_pulse = __HAL_TIM_GET_COMPARE(SERVO_PWM_TIM, SERVO_PWM_CHANNEL);
    char uf1[17], uf2[17];
    snprintf(uf1, sizeof(uf1), "Angle: %+.1f deg", test_angle);
    snprintf(uf2, sizeof(uf2), "Pulse: %lu us", current_pulse);

    OLED_ShowString(1, 1, "Servo Test Mode");
    OLED_ShowString(2, 1, uf1);
    OLED_ShowString(3, 1, uf2);
    OLED_ShowString(4, 1, "UP:+ DOWN:- K:0");

    // 3. 将角度波形输出至 VOFA+ 上位机
    VOFA_SendFrames(test_angle, (float)current_pulse, 0.0f);

    HAL_Delay(20);
}
