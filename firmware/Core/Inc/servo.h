/**
  ******************************************************************************
  * @file    servo.h
  * @brief   PWM舵机驱动头文件 (用于控制摆杆倾角)
  ******************************************************************************
  */

#ifndef __SERVO_H
#define __SERVO_H

#include "hardware_config.h"
#include "tuning_config.h"

// 舵机中位与极限机械角度限制定义 (防止摆杆倾斜过大导致小球跌落/砸伤机械结构)
#define SERVO_MID_PULSE_US    TUNE_SERVO_MID_PULSE_US
#define SERVO_ANGLE_MAX_DEG   TUNE_SERVO_MAX_DEG
#define SERVO_ANGLE_MIN_DEG   TUNE_SERVO_MIN_DEG

/* Keil Watch 可实时修改；程序运行期间只读取，不自动覆盖。 */
extern volatile float g_servo_positive_us_per_deg;
extern volatile float g_servo_negative_us_per_deg;

void Servo_Init(void);
void Servo_SetAngle(float angle_deg);
void Servo_SetPulse(uint32_t pulse_us);

/* ---------------- 调试接口 ---------------- */
void Servo_Test_Loop(void); // 在 main 循环中调用的舵机独立测试函数

#endif /* __SERVO_H */
