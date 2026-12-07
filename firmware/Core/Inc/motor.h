/**
  ******************************************************************************
  * @file    motor.h
  * @rief   双路直流电机驱动与编码器测速头文件 2]
  ******************************************************************************
  */

#ifndef __MOTOR_H
#define __MOTOR_H

#include "hardware_config.h"

// 电机 PWM 脉冲幅值限制（配合 CubeMX TIM1 设置的 ARR=999）
#define MOTOR_PWM_MAX    999
#define MOTOR_PWM_MIN   -999

extern volatile int16_t g_motor_left_pwm;
extern volatile int16_t g_motor_right_pwm;

void Motor_Init(void);
void Motor_SetSpeed(int16_t left_pwm, int16_t right_pwm);
void Motor_Stop(void);
void Encoder_ReadTicks(int16_t *left_ticks, int16_t *right_ticks);

/* ---------------- 调试接口 ---------------- */
void Motor_Test_Loop(void); // 在 main 循环中调用的电机与编码器独立测试函数

#endif /* __MOTOR_H */
